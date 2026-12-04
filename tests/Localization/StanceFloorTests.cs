using System.Collections.Generic;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Localization;

/// <summary>The stance floor fix (docs/LOCALIZATION.md): a standing robot's foot is on the floor the map shows.</summary>
public class StanceFloorTests
{
    /// <summary>A robot standing at the spawn of bunker 7 and spinning once; its frames as packets, the estimate
    /// raised by <paramref name="lift"/> from frame <paramref name="liftFrom"/> on (a bad landing).</summary>
    private static (List<TofPacket> Packets, BunkerLevel Level, Hopper Robot) StandingFrames(double lift, int liftFrom)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        var packets = new List<TofPacket>();
        world.TofFrameReady += (_, f) =>
        {
            TofPacket p = f.ToPacket(h.ResetCount, null, h.Firmware.Estimator.StanceFoot);
            packets.Add(packets.Count >= liftFrom ? Lifted(p, lift) : p);
        };
        world.Run(1);
        h.Input.YawRate = 1.5;
        world.Run(2 * System.Math.PI / 1.5 + 0.5);
        h.Input.YawRate = 0;
        world.Run(1.5);
        return (packets, level, h);
    }

    private static TofPacket Lifted(TofPacket p, double dz) => new()
    {
        Time = p.Time, Sequence = p.Sequence, Zones = p.Zones, FieldOfView = p.FieldOfView, Depression = p.Depression,
        MountPosition = p.MountPosition, Ranges = p.Ranges, Valid = p.Valid, TargetCount = p.TargetCount,
        TargetDistance = p.TargetDistance, TargetSigma = p.TargetSigma, TargetSignal = p.TargetSignal,
        TargetReflectance = p.TargetReflectance, EstimatedPosition = p.EstimatedPosition + new Vec3(0, 0, dz),
        EstimatedAttitude = p.EstimatedAttitude, GyroRate = p.GyroRate, ResetCount = p.ResetCount,
        AppliedCorrection = p.AppliedCorrection, StanceFoot = p.StanceFoot,
    };

    private static BaseStation Feed(List<TofPacket> packets, BaseStationParams p)
    {
        var bs = new BaseStation(p, MapBounds.Bunker);
        foreach (TofPacket f in packets) bs.Receive(f, f.Time);
        return bs;
    }

    [Fact]
    public void Standing_robot_sends_its_foot_and_it_costs_airtime()
    {
        var (packets, _, h) = StandingFrames(0, int.MaxValue);
        TofPacket last = packets[^1];
        Vec3 foot = Assert.NotNull(last.StanceFoot);
        Assert.InRange(foot.Z, -0.12, -0.05); // the leg hangs below the body
        TofPacket without = Lifted(last, 0);
        Assert.Equal(13, last.Bytes - new TofPacket
        {
            Time = without.Time, Sequence = without.Sequence, Zones = without.Zones, FieldOfView = without.FieldOfView,
            Depression = without.Depression, MountPosition = without.MountPosition, Ranges = without.Ranges, Valid = without.Valid,
            TargetCount = without.TargetCount, TargetDistance = without.TargetDistance, TargetSigma = without.TargetSigma,
            TargetSignal = without.TargetSignal, TargetReflectance = without.TargetReflectance,
            EstimatedPosition = without.EstimatedPosition, EstimatedAttitude = without.EstimatedAttitude,
            GyroRate = without.GyroRate, ResetCount = without.ResetCount, AppliedCorrection = null,
        }.Bytes);
        Assert.False(h.Fallen);
    }

    [Fact]
    public void FloorAround_finds_the_floor_under_the_spawn_and_nothing_in_the_air()
    {
        var (packets, level, _) = StandingFrames(0, int.MaxValue);
        BaseStation bs = Feed(packets, new BaseStationParams());
        double truth = level.Terrain.Height(level.Spawn.X, level.Spawn.Y);
        // asked from 30 cm too high and too low: the floor is the densest height band either way
        foreach (double ask in new[] { 0.3, -0.3, 0.0 })
        {
            double fz = Assert.NotNull(bs.Nav.FloorAround(new Vec3(level.Spawn.X, level.Spawn.Y, truth + ask), 0.25, 0.4));
            Assert.InRange(fz - truth, -0.02, 0.02);
            // weighting by height prior and by distance from the foot finds the same floor
            double fw = Assert.NotNull(bs.Nav.FloorAround(new Vec3(level.Spawn.X, level.Spawn.Y, truth + ask), 0.25, 0.4, prior: 0.12, spread: 0.1));
            Assert.InRange(fw - truth, -0.02, 0.02);
        }
        Assert.Null(bs.Nav.FloorAround(new Vec3(level.Spawn.X, level.Spawn.Y, truth + 1.2), 0.25, 0.4));
    }

    [Fact]
    public void A_25_cm_height_jump_while_standing_is_pulled_back_to_the_floor()
    {
        double lift = 0.25;
        var (packets, _, h) = StandingFrames(lift, 90);
        BaseStation reference = Feed(packets, new BaseStationParams());
        BaseStation fixedBs = Feed(packets, new BaseStationParams { StanceFloor = true });
        // the reference matcher cannot reach 25 cm (12 cm step limit, 15 cm search for the height refinement)
        Assert.True(reference.LastFrame!.Value.Position.Z - h.Position.Z > 0.1,
            $"reference error {reference.LastFrame!.Value.Position.Z - h.Position.Z:F3} m");
        double err = fixedBs.LastFrame!.Value.Position.Z - h.Position.Z;
        Assert.InRange(err, -0.03, 0.03);
        Assert.InRange(fixedBs.Correction.Translation.Z, -lift - 0.03, -lift + 0.03);
    }

    [Fact]
    public void Without_a_jump_the_fix_leaves_the_height_alone()
    {
        var (packets, _, h) = StandingFrames(0, int.MaxValue);
        BaseStation bs = Feed(packets, new BaseStationParams { StanceFloor = true });
        Assert.InRange(bs.LastFrame!.Value.Position.Z - h.Position.Z, -0.02, 0.02);
        Assert.InRange(Assert.NotNull(bs.LastStanceDz), -0.02, 0.02);
    }
}
