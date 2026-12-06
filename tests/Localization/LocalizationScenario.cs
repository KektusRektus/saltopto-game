using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Tests.Mapping;

namespace Saltopto.Tests.Localization;

/// <summary>One step of a scripted mission: hop to a point (offset from the spawn) with the on-board assist, or spin
/// in place for a scan.</summary>
public abstract record ScenarioStep
{
    public sealed record GoTo(double Dx, double Dy) : ScenarioStep;
    public sealed record Spin(double Turns = 1) : ScenarioStep;
}

/// <summary>Where the robot believed it was (its corrected estimate, the pose it sends) against the truth, measured
/// while standing after a step.</summary>
public readonly record struct PoseError(double Time, int Hops, double Xy, double Z, double YawDeg);

public sealed record ScenarioResult(string Name, int Seed, List<PoseError> Errors, bool Fallen, int Steps, int StepsDone,
    double MapMedian, double MapP90, int Loops, int Accepted, int Runs, string LoopNote = "")
{
    public double MaxXy => Errors.Count == 0 ? double.NaN : Errors.Max(e => e.Xy);
    public double MaxZ => Errors.Count == 0 ? double.NaN : Errors.Max(e => Math.Abs(e.Z));
    public double MaxYaw => Errors.Count == 0 ? double.NaN : Errors.Max(e => Math.Abs(e.YawDeg));
    public double FinalXy => Errors.Count == 0 ? double.NaN : Errors[^1].Xy;
    public double FinalZ => Errors.Count == 0 ? double.NaN : Errors[^1].Z;
}

/// <summary>
/// Localization benchmark: the whole chain (robot, dToF, radio, base station, correction downlink) on scripted missions
/// in bunker 7, scored against the truth. Truth is used only here, to measure.
/// </summary>
public static class LocalizationScenario
{
    /// <summary>Settle time after each step [s]: the hop-chain falls (DECISIONS.md, open) stay out of the measurement.</summary>
    public const double Pause = 1.5;
    public const double LegTimeout = 25;

    /// <summary>The missions. Offsets from the spawn of bunker 7 [m]; the start room spans about x -1.7..1.0,
    /// y -1.5..1.7, a 2 m wide corridor leads north from y 1.7 into the next room (centre about y +4.2).</summary>
    public static readonly (string Name, ScenarioStep[] Steps)[] Missions =
    {
        // Patrik's report (2026-12-04): a turn to the right and back to the start, then straight out and back
        ("out-and-back", new ScenarioStep[]
        {
            new ScenarioStep.Spin(), new ScenarioStep.GoTo(0, 1.0), new ScenarioStep.GoTo(0.6, 1.2), new ScenarioStep.GoTo(0, 0),
            new ScenarioStep.GoTo(-0.4, 2.4), new ScenarioStep.GoTo(-0.4, 3.8), new ScenarioStep.GoTo(-0.4, 2.4),
            new ScenarioStep.GoTo(0, 1.0), new ScenarioStep.GoTo(0, 0),
        }),
        // laps of the start room
        ("room-laps", new ScenarioStep[]
        {
            new ScenarioStep.Spin(), new ScenarioStep.GoTo(-1.0, 1.1), new ScenarioStep.GoTo(0.5, 1.1), new ScenarioStep.GoTo(0.5, -0.9),
            new ScenarioStep.GoTo(-1.0, -0.9), new ScenarioStep.GoTo(-1.0, 1.1), new ScenarioStep.GoTo(0.5, 1.1),
            new ScenarioStep.GoTo(0.5, -0.9), new ScenarioStep.GoTo(-1.0, -0.9), new ScenarioStep.GoTo(0, 0),
        }),
        // Patrik's path again, with a scan spin at every stop (what a careful operator does)
        ("out-and-back-scans", new ScenarioStep[]
        {
            new ScenarioStep.Spin(), new ScenarioStep.GoTo(0, 1.0), new ScenarioStep.GoTo(0.6, 1.2), new ScenarioStep.Spin(),
            new ScenarioStep.GoTo(0, 0), new ScenarioStep.GoTo(-0.4, 2.4), new ScenarioStep.Spin(), new ScenarioStep.GoTo(-0.4, 3.8),
            new ScenarioStep.Spin(), new ScenarioStep.GoTo(-0.4, 2.4), new ScenarioStep.Spin(), new ScenarioStep.GoTo(0, 1.0),
            new ScenarioStep.GoTo(0, 0), new ScenarioStep.Spin(),
        }),
        // Patrik (2026-12-04): several trips out and back; the error when back at the start is what he sees
        ("expeditions", Trips(spinAtHome: false)),
        ("expeditions-spin", Trips(spinAtHome: true)),
        // no scan spin first: the map starts from what the first hops see
        ("no-scan", new ScenarioStep[]
        {
            new ScenarioStep.GoTo(0, 1.2), new ScenarioStep.GoTo(-0.4, 3.0), new ScenarioStep.GoTo(0, 1.2), new ScenarioStep.GoTo(0, 0),
        }),
    };

    private static ScenarioStep[] Trips(bool spinAtHome)
    {
        var steps = new List<ScenarioStep> { new ScenarioStep.Spin() };
        for (int k = 0; k < 3; k++)
        {
            steps.Add(new ScenarioStep.GoTo(0, 1.0));
            steps.Add(new ScenarioStep.GoTo(-0.4, 2.4));
            steps.Add(new ScenarioStep.GoTo(-0.4, 3.8));
            steps.Add(new ScenarioStep.GoTo(-0.4, 2.4));
            steps.Add(new ScenarioStep.GoTo(0, 0));
            if (spinAtHome) steps.Add(new ScenarioStep.Spin());
        }
        return steps.ToArray();
    }

    public static ScenarioResult Run(string name, ScenarioStep[] steps, int seed, BaseStationParams? baseParams = null, HopperParams? robot = null)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(robot ?? new HopperParams(), new Rng(4242 + seed), level.Spawn, tofRng: new Rng(5150 + seed));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777 + seed), level.Base);
        var bs = new BaseStation(baseParams ?? new BaseStationParams(), MapBounds.Bunker);
        link.Delivered = bs.Receive;
        link.CorrectionSource = () => bs.Correction;

        var errors = new List<PoseError>();
        int done = 0;
        world.Run(1);
        foreach (ScenarioStep step in steps)
        {
            if (h.Fallen) break;
            switch (step)
            {
                case ScenarioStep.Spin s:
                    h.Input.YawRate = 1.5;
                    world.Run(s.Turns * 2 * Math.PI / 1.5);
                    h.Input.YawRate = 0;
                    break;
                case ScenarioStep.GoTo g:
                    h.Assist.GoTo(level.Spawn + new Vec2(g.Dx, g.Dy), world.Time);
                    double t0 = world.Time;
                    while (h.Assist.State == GoToState.Going && world.Time - t0 < LegTimeout) world.Run(0.05);
                    if (h.Assist.State == GoToState.Going) h.Assist.Cancel();
                    break;
            }
            world.Run(Pause);
            if (h.Fallen) break;
            done++;
            Vec3 e = h.Firmware.Estimator.Position, p = h.Position;
            double dyaw = (h.Firmware.Estimator.Attitude.Yaw - h.Attitude.Yaw) * 180 / Math.PI;
            dyaw -= 360 * Math.Round(dyaw / 360);
            errors.Add(new PoseError(world.Time, h.Hops, MathUtil.Hypot(e.X - p.X, e.Y - p.Y), e.Z - p.Z, dyaw));
        }
        var map = BaseStationPropertyTests.TruthError(bs.Map, level.Terrain);
        return new ScenarioResult(name, seed, errors, h.Fallen, steps.Length, done, map.Median, map.P90, bs.Matcher.Loops, bs.Matcher.Accepted, bs.Matcher.Runs,
            $"tries {bs.Matcher.LoopTries}" + (bs.Matcher.LastLoopTry is { } lt ? $", last: ok {lt.Ok} rej {lt.Rejected} used {lt.Used}/{lt.Points} rms {lt.Rms * 100:F1} cm info {lt.Information:F0} dt {lt.Dt.Length * 100:F0} cm dth {lt.Dth * 57.3:F1}°" : ""));
    }
}
