using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// The quadruped as a unit in the game: body and gait (<see cref="Quadruped"/>), the hopper's IMU, the navigation
/// filter (<see cref="WalkerEstimator"/>: IMU, leg odometry and the base station's SLAM correction in one Kalman
/// filter), dToF and camera on the nose, radio, strobe and battery. No laser.
/// <para>The gait controller balances on the true body state (it stands in for an on-board stabiliser that is good
/// enough over one step); everything that leaves the robot (packets, the operator's view) uses the filter's
/// estimate.</para>
/// </summary>
public sealed class WalkerRobot : IRobot
{
    public const double Dt = Quadruped.Dt;

    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly Vec3[] _legPrev = new Vec3[4];
    private readonly bool[] _standPrev = new bool[4];
    private Quat _attPrev;
    private double _legClock;
    private int _stepsHeard;
    private double _noise;

    /// <param name="rng">The robot's own random stream (IMU noise and biases, joint encoders).</param>
    public WalkerRobot(WalkerParams p, ITerrain terrain, Rng rng, Vec2 spawn, double yaw = Math.PI / 2)
    {
        Params = p;
        _terrain = terrain;
        _rng = rng;
        Body = new Quadruped(p.Body, terrain, new TerrainFootholds(terrain), spawn, yaw) { Input = { Gait = WalkerGait.Auto } };
        Imu = new Imu(p.Electronics, rng);
        Battery = new Battery(p.CapacityAh, p.InternalResistance);
        Gun = p.Shotgun is { } g ? new Shotgun(g) : null;
        Estimator = new WalkerEstimator(p.Electronics.G, p.Electronics.GyroNoise, p.Electronics.AccNoise, p.OdometryDrift, p.OdometryYawDrift);
        Reset(spawn, yaw);
    }

    public WalkerParams Params { get; }
    public Quadruped Body { get; }
    public WalkerInput Input => Body.Input;
    public Imu Imu { get; }
    public WalkerEstimator Estimator { get; }
    public Battery Battery { get; }
    public PowerBreakdown Power { get; private set; }
    public PowerBreakdown Energy { get; private set; }

    public Sensors.TofSensor? Tof { get; internal set; }
    public Sensors.CameraSensor? Camera { get; internal set; }
    public Radio.RadioLink? Radio { get; internal set; }
    public Sensors.Lidar? Lidar { get; internal set; }
    /// <summary>The shotgun on its back (null: none fitted).</summary>
    public Shotgun? Gun { get; }

    public Vec3 Position => Body.Position;
    public Vec3 Velocity => Body.Velocity;
    public Quat Attitude => Body.Attitude;
    /// <summary>Body frame [rad/s].</summary>
    public Vec3 AngularVelocity => Body.AngularVelocity;
    public bool Fallen => Body.Fallen;
    public bool Trapped => Body.Trapped;
    public bool Armed { get; private set; } = true;

    public double StrobeReadyAt { get; set; }
    public int StrobeFlashes { get; set; }
    public double StrobeRange => Params.Electronics.StrobeRange;
    public double StrobeRecharge => Params.Electronics.StrobeRecharge;

    /// <summary>Footfalls a creature hears: every trot step, every fourth crawl step (the crawl places its feet).</summary>
    public int Noises { get; private set; }

    public int ResetCount { get; private set; }
    public MapCorrection? AppliedCorrection { get; private set; }
    public MapCorrection? PendingCorrection { get; private set; }
    public int CorrectionsApplied { get; private set; }
    public void ReceiveCorrection(MapCorrection c) => PendingCorrection = c;

    /// <summary>Where a standing foot is under the body, from the joint encoders (null: none standing) [m].</summary>
    public double? HeightAboveFeet { get; private set; }
    /// <summary>The feet in the body frame from the joint encoders (FL, FR, HL, HR) at the last leg odometry [m].</summary>
    public IReadOnlyList<Vec3> EncoderFeet => _legPrev;
    /// <summary>Bit i: leg i stands (in stance and touching) at the last leg odometry.</summary>
    public byte StanceMask { get; private set; }

    // world bookkeeping (sensor and radio schedules), as on the hopper
    internal double TofLastTime { get; set; }
    internal double ChannelLastTime { get; set; }
    internal double CorrectionLastTime { get; set; }
    internal List<(double Ready, Packet Packet)> CameraOut { get; } = new();

    /// <summary>Puts the walker standing at <paramref name="spawn"/>; the filter restarts from this pose and the gyro
    /// is calibrated again.</summary>
    public void Reset(Vec2 spawn, double yaw)
    {
        Body.Reset(spawn, yaw);
        ResetCount++;
        AppliedCorrection = PendingCorrection = null;
        Armed = true;
        Estimator.Reset(Body.Position, Body.Attitude, Imu.CalibrateGyro());
        _attPrev = Body.Attitude;
        Array.Clear(_standPrev);
        _legClock = 0;
        _stepsHeard = Body.Steps;
        _noise = 0;
    }

    public void Kick(Vec3 dv, Vec3 dw) => Body.Shove(dv, dw);

    public ModuleSettings Modules => new()
    {
        Tof = Tof?.Params,
        Camera = Camera?.Params,
        Led = Camera is { } c ? LedParams.Of(c.Params) : null,
        Lidar = Lidar?.Params,
    };

    public int ConfigsApplied { get; private set; }

    /// <summary>New module settings arrived over the radio: each module uses them from its next frame on.</summary>
    public void Configure(ModuleSettings m)
    {
        ModuleSettings before = Modules;
        if (m.Tof is { } t && Tof is { } tof) tof.Params = t;
        if (m.Camera is { } cp && Camera is { } cam) cam.Params = cp with { Led = cam.Params.Led, LedK = cam.Params.LedK };
        if (m.Led is { } led && Camera is { } cam2) cam2.Params = led.Into(cam2.Params);
        if (m.Lidar is { } l && Lidar is { } lidar) lidar.Params = l;
        if (Modules != before) ConfigsApplied++;
    }

    /// <summary>One firmware tick of <see cref="Dt"/> at world time <paramref name="time"/>: body, IMU, filter, power.</summary>
    public void Step(double time)
    {
        if (!Armed) { Input.Velocity = new Vec2(0, 0); Input.TurnRate = 0; }
        Vec3 v0 = Body.Velocity;
        Body.Step();
        Imu.Sample(Body.AngularVelocity, Body.Attitude, (Body.Velocity - v0) * (1 / Dt));
        Estimator.Predict(Dt, Imu.Gyro, Imu.Acc);
        _legClock += Dt;
        if (_legClock >= Params.LegOdometryPeriod - 1e-9) LegOdometry();
        if (PendingCorrection is { } pc && !Body.Fallen)
        {
            AppliedCorrection = Estimator.FuseCorrection(AppliedCorrection ?? MapCorrection.Zero, pc, Params.SlamPositionSigma, Params.SlamYawSigma);
            PendingCorrection = null;
            CorrectionsApplied++;
        }
        Listen();
        Draw(time);
    }

    /// <summary>Standing feet do not move: their displacement in the body frame over the period is the body's
    /// displacement. Nothing standing and the gyro quiet (lying after a fall): it is not moving.</summary>
    private void LegOdometry()
    {
        double dt = _legClock;
        _legClock = 0;
        Mat3 r = Mat3.FromQuat(Body.Attitude);
        // the body's turn over the period from the filter's attitude (gyro): feet then give the displacement in the
        // body frame of now
        Mat3 re = Mat3.FromQuat(Estimator.Attitude), rp = Mat3.FromQuat(_attPrev);
        Vec3 sum = Vec3.Zero;
        double height = 0;
        int n = 0, standing = 0;
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Body.Legs[i];
            Vec3 enc = r.TransposeMultiply(l.Foot - Body.Position) + Noise(Params.EncoderNoise);
            bool stand = l.Phase == LegPhase.Stance && l.Touching;
            if (stand)
            {
                standing++;
                height -= (re * enc).Z;
                if (_standPrev[i]) { sum += (rp * _legPrev[i] - re * enc) * (1 / dt); n++; }
            }
            _legPrev[i] = enc;
            _standPrev[i] = stand;
        }
        _attPrev = Estimator.Attitude;
        byte mask = 0;
        for (int i = 0; i < 4; i++) if (_standPrev[i]) mask |= (byte)(1 << i);
        StanceMask = mask;
        HeightAboveFeet = standing > 0 ? height / standing : null;
        if (n > 0) Estimator.UpdateBodyVelocity(re.TransposeMultiply(sum * (1.0 / n)), Params.LegVelocitySigma / Math.Sqrt(n));
        else if (standing == 0 && Estimator.Gyro.Length < 0.05 && Math.Abs(Imu.Acc.Length - Params.Electronics.G) < 0.3)
            Estimator.UpdateStill(0.02);
    }

    private Vec3 Noise(double s) => new(_rng.NextGaussian() * s, _rng.NextGaussian() * s, _rng.NextGaussian() * s);

    private void Listen()
    {
        int steps = Body.Steps - _stepsHeard;
        if (steps <= 0) { _stepsHeard = Body.Steps; return; }
        _stepsHeard = Body.Steps;
        _noise += steps * (Body.Gait == WalkerGait.Trot ? 1.0 : 0.25);
        while (_noise >= 1) { _noise -= 1; Noises++; }
    }

    private void Draw(double time)
    {
        HopperParams e = Params.Electronics;
        double v = Battery.UpdateVoltage();
        if (Battery.Soc <= 0.001 && Armed) Armed = false;
        double legs = 0;
        if (Armed)
        {
            double speed = MathUtil.Hypot(Body.Velocity.X, Body.Velocity.Y);
            legs = Body.Fallen ? Params.PowerLegsRecover
                : Params.PowerLegsHold + Params.PowerLegsWalk * Math.Min(1, speed / Params.Body.TrotMaxSpeed);
        }
        double el = Armed ? e.PowerEsp : 0;
        double tof = Armed && Tof is { } ts ? Sensors.TofOptics.Power(ts.Params) : 0;
        double rad = Radio?.Power(time) ?? 0;
        double cam = Armed && Camera is not null ? e.PowerCameraIdle : 0;
        if (Camera is { Last: { } still } c && time < c.BusyUntil)
            cam += e.PowerCameraActive + (still.Led && time < c.LastTime + still.Timing.Grab ? LedParams.Of(c.Params).Power(e.PowerCameraLed) : 0);
        if (time < StrobeReadyAt) cam += e.PowerStrobe;
        double lidar = Armed && Lidar is { Params.On: true } li ? li.Params.Power : 0;
        Power = new PowerBreakdown(el, 0, 0, tof, rad, cam, legs, lidar);
        Energy = Energy.Add(Power, Dt);
        Battery.Draw(Power.Total, v, Dt);
    }
}
