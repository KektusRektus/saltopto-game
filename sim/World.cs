using Saltopto.Sim.Numerics;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Sensors;

namespace Saltopto.Sim;

/// <summary>
/// The simulated world: terrain, robots and the clock. <see cref="Step"/> advances one physics tick of
/// <see cref="Dt"/>; firmware (estimator, controller) runs every <see cref="FirmwareDivider"/> ticks, the dToF sensor
/// at its frame rate (frames go into the radio), the channel every 50 ms, the radio every 1 ms, the base station's
/// correction back down every 0.5 s, the on-board assist every 20 ms.
/// Reference: <c>class Sim</c> in reference/core.js (only the parts ported so far).
/// </summary>
public sealed class World
{
    /// <summary>Physics time step [s] (20 kHz).</summary>
    public const double Dt = 5e-5;
    /// <summary>Firmware period in physics ticks (1 kHz).</summary>
    public const int FirmwareDivider = 20;
    public const double FirmwareDt = 1e-3;

    private readonly List<Hopper> _robots = new();

    public World(ITerrain terrain) => Terrain = terrain;

    public ITerrain Terrain { get; }
    /// <summary>Simulated time [s] and physics ticks so far.</summary>
    public double Time { get; private set; }
    public long Steps { get; private set; }
    public IReadOnlyList<Hopper> Robots => _robots;

    /// <summary>Called with every new dToF frame (the link will take them from here).</summary>
    public System.Action<Hopper, TofFrame>? TofFrameReady { get; set; }

    /// <param name="rng">The robot's own random stream (IMU noise and biases).</param>
    /// <param name="tofRng">The dToF sensor's own random stream; null = no sensor fitted.</param>
    public Hopper AddHopper(HopperParams p, Rng rng, Numerics.Vec2 spawn, double yaw = System.Math.PI / 2, Rng? tofRng = null)
    {
        var h = new Hopper(p, Terrain, rng, spawn, yaw);
        if (tofRng != null) h.Tof = new TofSensor(p.Tof, Terrain, tofRng);
        _robots.Add(h);
        return h;
    }

    /// <summary>Fits a radio to <paramref name="h"/> talking to a base station at <paramref name="basePosition"/>; dToF
    /// frames then go out as packets. <paramref name="rng"/> is the link's own random stream.</summary>
    public RadioLink FitRadio(Hopper h, LinkParams p, Rng rng, Numerics.Vec2 basePosition)
    {
        h.Radio = new RadioLink(p, Terrain, rng, basePosition);
        return h.Radio;
    }

    /// <summary>Downlink period of the base station's correction [s]. Reference: <c>smUplinkPeriod</c>.</summary>
    public const double CorrectionPeriod = 0.5;

    public void Step()
    {
        bool tick = Steps % FirmwareDivider == 0;
        var clock = new StepClock(Time, tick, tick, FirmwareDt, FirmwareDt);
        foreach (Hopper h in _robots) h.Step(Dt, h.Input, clock);
        Time += Dt;
        Steps++;
        foreach (Hopper h in _robots)
        {
            if (h.Tof is { } tof && Time - h.TofLastTime >= tof.Period)
            {
                h.TofLastTime = Time;
                var est = h.Firmware.Estimator;
                TofFrame f = tof.Capture(Time, new TofPose(h.Position, h.Attitude, h.Velocity, h.AngularVelocity),
                    est.Position, est.Attitude, est.Gyro.Length);
                TofFrameReady?.Invoke(h, f);
                h.Radio?.Push(f.ToPacket(h.ResetCount, h.AppliedCorrection, est.StanceFoot));
            }
            if (h.Radio is { } radio)
            {
                if (Time - h.ChannelLastTime >= 0.05)
                {
                    h.ChannelLastTime = Time;
                    radio.UpdateChannel(Time, h.Position);
                }
                if (tick) radio.Process(Time);
            }
            h.Assist.Tick(Time);
            if (h.Radio is { CorrectionSource: { } source } link && Time - h.CorrectionLastTime >= CorrectionPeriod)
            {
                // the base station's current correction, as state (idempotent: a lost packet just waits for the next)
                h.CorrectionLastTime = Time;
                MapCorrection m = source(), a = h.AppliedCorrection ?? MapCorrection.Zero;
                bool changed = (m.Translation - a.Translation).Length > 0.01 || System.Math.Abs(m.Theta - a.Theta) > 0.2 * MathUtil.Deg;
                if (changed && link.SendCorrection()) h.ReceiveCorrection(m);
            }
        }
    }

    /// <summary>Runs whole ticks for (about) <paramref name="seconds"/> of simulated time.</summary>
    public void Run(double seconds)
    {
        long n = (long)Numerics.MathUtil.JsRound(seconds / Dt);
        for (long i = 0; i < n; i++) Step();
    }
}
