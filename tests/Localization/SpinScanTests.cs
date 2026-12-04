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
    private static (List<TofPacket> Packets, Hopper Robot) TwoSpins(Vec3 offset, double secondTurns)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        var packets = new List<TofPacket>();
        bool shifted = false;
        world.TofFrameReady += (_, f) =>
        {
            TofPacket p = f.ToPacket(h.ResetCount, null, h.Firmware.Estimator.StanceFoot);
            packets.Add(shifted ? Shifted(p, offset) : p);
        };
        world.Run(1);
        h.Input.YawRate = 1.5;
        world.Run(2 * Math.PI / 1.5);
        h.Input.YawRate = 0;
        world.Run(1.5);
        shifted = true;
        h.Input.YawRate = 1.5;
        world.Run(secondTurns * 2 * Math.PI / 1.5);
        h.Input.YawRate = 0;
        world.Run(4);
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
    public void Spin_scans_are_off_by_default_and_change_nothing_then()
    {
        var (packets, _) = TwoSpins(Vec3.Zero, 1);
        BaseStation bs = Feed(packets, new BaseStationParams());
        Assert.Null(bs.Anchors);
        Assert.Equal(0, bs.Matcher.SpinRuns);
    }
}
