using System;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Missions;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Missions;

/// <summary>The VS1 mission: a cabinet deep in the bunker to sweep with the laser, floor to map, ways to fail.</summary>
public class MissionTests
{
    private static MissionEvidence Nothing => new(0, (_, _) => 0);

    [Fact]
    public void The_cabinet_stands_free_in_a_far_room_and_a_reset_keeps_it()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        int prims = level.Terrain.Prims.Count;
        var m = new Mission(level, new Rng(77));
        Aabb c = m.Cabinet;
        double cx = (c.X0 + c.X1) / 2, cy = (c.Y0 + c.Y1) / 2;
        Assert.True(MathUtil.Hypot(cx - level.Spawn.X, cy - level.Spawn.Y) > 8);
        Assert.True(level.Terrain.SolidAt(new Vec3(cx, cy, 0.35)));
        Assert.Contains("of the entry", m.Hint);
        var again = new Mission(level, new Rng(77));
        Assert.Equal(prims + 1, level.Terrain.Prims.Count);
        Assert.Equal(c, again.Cabinet);
    }

    [Fact]
    public void Objectives_follow_the_evidence()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn);
        var m = new Mission(level, new Rng(77));
        m.Update(1, h, world.Things, new MissionEvidence(20, (_, _) => 300));
        Assert.Equal(MissionResult.Running, m.Result);
        Assert.Equal(0.5, m.Objectives[0].Progress, 6);
        Assert.Equal(0.5, m.Objectives[1].Progress, 6);
        m.Update(2, h, world.Things, new MissionEvidence(Mission.AreaGoal, (_, _) => Mission.LaserGoal));
        Assert.Equal(MissionResult.Complete, m.Result);
        Assert.Equal(2, m.EndTime);
    }

    [Fact]
    public void A_unit_without_a_laser_maps_the_cabinet_with_the_dtof()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        var w = world.AddWalker(new Saltopto.Sim.Robots.Walkers.WalkerParams(), new Rng(4242), level.Spawn);
        var m = new Mission(level, new Rng(77), laser: false);
        Aabb c = m.Cabinet;
        Vec3? lowest = null;
        m.Update(1, w, world.Things, new MissionEvidence(Mission.AreaGoal, (_, _) => 10_000, (lo, _) => { lowest = lo; return 20; }));
        Assert.Contains("dToF", m.Objectives[0].Text);
        var lidar = new Mission(level, new Rng(77), laser: true, scanner: "lidar");
        lidar.Update(1, w, world.Things, new MissionEvidence(0, (_, _) => Mission.LaserGoal, (_, _) => 0));
        Assert.Contains("lidar", lidar.Objectives[0].Text);
        Assert.True(lidar.Objectives[0].Done);
        Assert.Equal(0.5, m.Objectives[0].Progress, 6);
        Assert.True(lowest!.Value.Z > c.Z0 + 0.05, "the floor around the cabinet does not count");
        m.Update(2, w, world.Things, new MissionEvidence(Mission.AreaGoal, (_, _) => 0, (_, _) => Mission.MapCellGoal));
        Assert.Equal(MissionResult.Complete, m.Result);
    }

    [Fact]
    public void A_flat_battery_fails_the_mission()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams { CapacityAh = 0.0003 }, new Rng(4242), level.Spawn);
        var m = new Mission(level, new Rng(77));
        for (int i = 0; i < 40 && m.Result == MissionResult.Running; i++)
        {
            world.Run(0.25);
            m.Update(world.Time, h, world.Things, Nothing);
        }
        Assert.Equal(MissionResult.Failed, m.Result);
        Assert.Contains("Battery", m.FailReason);
    }

    [Fact]
    public void A_laser_sweep_in_front_of_the_cabinet_completes_the_scan()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var m = new Mission(level, new Rng(77));
        Aabb c = m.Cabinet;
        var cc = new Vec2((c.X0 + c.X1) / 2, (c.Y0 + c.Y1) / 2);
        // stand 0.9 m away, facing it, from a side with nothing in between
        var world = new World(level.Terrain);
        Vec2 at = default;
        double yaw = 0;
        for (int k = 0; k < 16; k++)
        {
            double a = k * Math.Tau / 16;
            at = new Vec2(cc.X + Math.Cos(a) * 0.95, cc.Y + Math.Sin(a) * 0.95);
            yaw = a + Math.PI;
            // clear line to the cabinet at laser height: the first thing a ray meets is the cabinet's face
            var from = new Vec3(at.X, at.Y, 0.15);
            var dir = new Vec3(-Math.Cos(a), -Math.Sin(a), 0);
            if (!level.Terrain.SolidAt(new Vec3(at.X, at.Y, 0.3)) && level.Terrain.RayAll(from, dir, 2, null) is { } hit && hit.T > 0.5 && hit.T < 0.8) break;
        }
        Hopper h = world.AddHopper(new HopperParams { Laser = new LaserParams { Mode = LaserMode.Cif, Sector = 60 * MathUtil.Deg } },
            new Rng(4242), at, yaw, tofRng: new Rng(5150), laserRng: new Rng(3030));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        link.Ideal = true; // far from the entry: the debug radio, this is about the laser
        var station = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        link.Delivered = station.Receive;
        world.Run(1.5);
        Assert.False(h.Fallen, $"fell at {at} yaw {yaw:F2}, cabinet {cc}");
        Assert.NotNull(world.StartLaser(h));
        for (int i = 0; i < 300 && h.Laser!.Busy; i++) world.Run(0.1);
        world.Run(0.5);
        m.Update(world.Time, h, world.Things, new MissionEvidence(0, station.Laser.CountIn));
        Assert.True(m.Objectives[0].Done, $"{m.Objectives[0].Note}: frames {h.Laser!.Frames} rx {station.LaserFramesReceived} cells {station.Laser.Count} robot {h.Position} cab {c}");
    }
}
