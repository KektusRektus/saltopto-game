using System;
using System.Collections.Generic;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots.Walkers;
using Saltopto.Sim.Sensors;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Sensors;

/// <summary>The walker's two-axis lidar: where it looks, what reaches the base station, how far and how exact.</summary>
public class LidarTests
{
    private readonly ITestOutputHelper _out;
    public LidarTests(ITestOutputHelper output) => _out = output;

    [Fact]
    public void The_beam_sweeps_a_tilted_plane_turned_by_the_head()
    {
        Vec3 ahead = LidarGeometry.Direction(0, 0, 0.5);
        Assert.Equal(1, ahead.X, 9);
        Vec3 down = LidarGeometry.Direction(0, Math.PI / 2, 0);
        Assert.Equal(-1, down.Z, 9);
        Vec3 tilted = LidarGeometry.Direction(0, Math.PI / 2, 30 * MathUtil.Deg);
        Assert.Equal(-Math.Cos(30 * MathUtil.Deg), tilted.Z, 9); // leans off vertical
        Assert.Equal(1, tilted.Length, 9);
        Vec3 left = LidarGeometry.Direction(Math.PI / 2, 0, 0.3);
        Assert.Equal(1, left.Y, 9);
    }

    private static Terrain Room()
    {
        var t = new Terrain(26, 0.05);
        t.AddBox(new Vec3(3, 0, 0.35), new Vec3(0.5, 0.5, 0.7), Materials.PaintedSteel, "box");
        t.AddBox(new Vec3(7, 0, 1), new Vec3(0.2, 12, 2), Materials.Concrete, "wall");
        t.AddBox(new Vec3(-12.5, 0, 1), new Vec3(0.2, 12, 2), Materials.Concrete, "far wall");
        t.BuildGrid();
        return t;
    }

    [Fact]
    public void Its_points_reach_the_base_and_land_on_the_surfaces_out_to_ten_metres()
    {
        Terrain t = Room();
        var world = new World(t);
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(1), new Vec2(0, 0), 0, lidarRng: new Rng(2));
        RadioLink link = world.FitRadio(w, new LinkParams(), new Rng(3), new Vec2(-1, 0));
        var station = new BaseStation(new BaseStationParams { ScanMatch = false }, new MapBounds(t.Origin, t.Size));
        var placed = new List<Vec3>();
        station.LaserPoints += pts => placed.AddRange(pts);
        link.Delivered = station.Receive;
        world.Run(3);
        int floor = 0, box = 0, wall = 0, farWall = 0, bad = 0;
        foreach (Vec3 p in placed)
        {
            if (Math.Abs(p.Z) < 0.06) floor++;
            else if (p.X > 2.65 && p.X < 3.35 && Math.Abs(p.Y) < 0.35 && p.Z < 0.8) box++;
            else if (Math.Abs(p.X - 6.9) < 0.08) wall++;
            else if (p.X < -9) farWall++;
            else bad++;
        }
        double heard = w.Lidar!.Points / 3.0;
        _out.WriteLine($"{station.LidarPacketsReceived} packets, {placed.Count} points ({heard:F0}/s): floor {floor}, box {box}, wall {wall}, beyond range {farWall}, elsewhere {bad}");
        Assert.True(heard > 200 && heard <= 2000, $"{heard:F0} returns a second"); // no ceiling here: the upper half sees nothing
        Assert.True(box > 8 && wall > 30 && floor > 100, "sparse at 2000 points a second, but on every surface");
        Assert.Equal(0, farWall); // 12.5 m away: out of range (concrete: about 7.8 m)
        Assert.True(bad < placed.Count / 50, $"{bad} points off every surface");
        Assert.True(w.Power.Lidar > 4);
    }

    [Fact]
    public void Off_it_sends_nothing_and_draws_nothing()
    {
        var world = new World(Room());
        var p = new WalkerParams { Lidar = new LidarParams { On = false } };
        WalkerRobot w = world.AddWalker(p, new Rng(1), new Vec2(0, 0), 0, lidarRng: new Rng(2));
        world.Run(1);
        Assert.Equal(0, w.Lidar!.Packets);
        Assert.Equal(0, w.Power.Lidar);
    }
}
