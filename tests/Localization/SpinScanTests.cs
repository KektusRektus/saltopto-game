using System;
using System.Collections.Generic;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Localization;

/// <summary>Spin scans (docs/LOCALIZATION.md): a turn in place is registered as one 360 degree scan to the trusted
/// earlier spins.</summary>
public class SpinScanTests
{
    /// <summary>The robot stands at the spawn of bunker 7, spins once, stands, then turns <paramref name="secondTurns"/>
    /// and stands again. From the second spin on its estimate is off by <paramref name="offset"/> (drift collected
    /// on the way, as if it had hopped around and come back).</summary>
    private static (List<TofPacket> Packets, Hopper Robot) TwoSpins(Vec3 offset, double secondTurns) =>
        TwoSpins(offset, secondTurns, 0, out _);

    /// <param name="ramp">Seconds of standing between the spins over which the offset grows from zero (a slow drift).</param>
    /// <param name="truth">True position per frame sequence.</param>
    private static (List<TofPacket> Packets, Hopper Robot) TwoSpins(Vec3 offset, double secondTurns, double ramp,
        out Dictionary<int, Vec3> truth)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        var packets = new List<TofPacket>();
        var tr = new Dictionary<int, Vec3>();
        double share = 0;
        world.TofFrameReady += (_, f) =>
        {
            tr[f.Sequence] = f.TruePosition;
            TofPacket p = f.ToPacket(h.ResetCount, null, h.Firmware.Estimator.StanceFoot);
            packets.Add(share > 0 ? Shifted(p, offset * share) : p);
        };
        world.Run(1);
        h.Input.YawRate = 1.5;
        world.Run(2 * Math.PI / 1.5);
        h.Input.YawRate = 0;
        world.Run(1.5);
        for (double t = 0; t < ramp; t += World.Dt)
        {
            share = t / ramp;
            world.Step();
        }
        share = 1;
        h.Input.YawRate = 1.5;
        world.Run(secondTurns * 2 * Math.PI / 1.5);
        h.Input.YawRate = 0;
        world.Run(4);
        truth = tr;
        return (packets, h);
    }

    private static TofPacket Shifted(TofPacket p, Vec3 d) => new()
    {
        Time = p.Time, Sequence = p.Sequence, Zones = p.Zones, FieldOfView = p.FieldOfView, Depression = p.Depression,
        MountPosition = p.MountPosition, Ranges = p.Ranges, Valid = p.Valid, TargetCount = p.TargetCount,
        TargetDistance = p.TargetDistance, TargetSigma = p.TargetSigma, TargetSignal = p.TargetSignal,
        TargetReflectance = p.TargetReflectance, EstimatedPosition = p.EstimatedPosition + d,
        EstimatedAttitude = p.EstimatedAttitude, GyroRate = p.GyroRate, ResetCount = p.ResetCount,
        AppliedCorrection = p.AppliedCorrection, StanceFoot = p.StanceFoot,
    };

    private static BaseStation Feed(List<TofPacket> packets, BaseStationParams p)
    {
        var bs = new BaseStation(p, MapBounds.Bunker);
        foreach (TofPacket f in packets) bs.Receive(f, f.Time);
        return bs;
    }

    private static double XyError(BaseStation bs, Hopper h)
    {
        PlacedFrame f = bs.LastFrame!.Value;
        return MathUtil.Hypot(f.Position.X - h.Position.X, f.Position.Y - h.Position.Y);
    }

    [Fact]
    public void A_second_spin_snaps_onto_the_first_and_removes_the_drift()
    {
        var offset = new Vec3(0.09, -0.07, 0);
        var (packets, h) = TwoSpins(offset, 1);
        BaseStation spin = Feed(packets, new BaseStationParams { StanceFloor = true, SpinScan = true });
        Assert.Equal(2, spin.AnchorScans);
        Assert.True(spin.Matcher.LastSpinApplied);
        Assert.True(XyError(spin, h) < 0.02, $"spin scan error {XyError(spin, h):F3} m");
        Assert.Empty(spin.PendingSpin);
    }

    [Fact]
    public void A_half_turn_is_no_scan_and_goes_in_batch_by_batch()
    {
        var (packets, _) = TwoSpins(new Vec3(0.09, -0.07, 0), 0.5);
        BaseStation bs = Feed(packets, new BaseStationParams { StanceFloor = true, SpinScan = true });
        Assert.Equal(1, bs.AnchorScans);
        Assert.Equal(0, bs.Matcher.SpinRuns); // the first spin had nothing to register to, the half turn is too short
        Assert.Empty(bs.PendingSpin);
        Assert.Equal(packets.Count - packets.Count % bs.Params.Batch, bs.Matcher.Log.Count);
    }

    [Fact]
    public void With_the_pose_graph_an_anchored_spin_also_fixes_the_path_behind_it()
    {
        // drift grows over 6 s of standing between the spins; the second spin is anchored to the first
        var (packets, _) = TwoSpins(new Vec3(0.09, -0.07, 0), 1, 6, out var truth);
        double MidError(BaseStation bs)
        {
            // frames from the middle of the drift, as the map now places them
            double t0 = packets[0].Time;
            var errs = new List<double>();
            foreach (Matcher.LogEntry e in bs.Matcher.Log)
            {
                double t = e.Frame.Time - t0;
                if (t < 1 + 2 * Math.PI / 1.5 + 1.5 + 2 || t > 1 + 2 * Math.PI / 1.5 + 1.5 + 4) continue;
                PlacedFrame g = Matcher.Place(e);
                Vec3 p = truth[e.Frame.Sequence];
                errs.Add(MathUtil.Hypot(g.Position.X - p.X, g.Position.Y - p.Y));
            }
            errs.Sort();
            return errs[errs.Count / 2];
        }
        BaseStation spin = Feed(packets, new BaseStationParams { StanceFloor = true, SpinScan = true });
        BaseStation graph = Feed(packets, new BaseStationParams { StanceFloor = true, SpinScan = true, PoseGraph = true });
        Assert.Equal(1, graph.Matcher.GraphSolves);
        Assert.True(MidError(graph) < 0.6 * MidError(spin), $"graph {MidError(graph):F3} m, without {MidError(spin):F3} m");
        Assert.True(MidError(graph) < 0.03, $"graph {MidError(graph):F3} m");
    }

    [Fact]
    public void Spin_scans_are_off_by_default_and_change_nothing_then()
    {
        var (packets, _) = TwoSpins(Vec3.Zero, 1);
        BaseStation bs = Feed(packets, new BaseStationParams());
        Assert.Null(bs.Anchors);
        Assert.Equal(0, bs.Matcher.SpinRuns);
    }
}
