using System;
using System.Linq;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Mapping;

/// <summary>The base station flags returns from something that steps into space it has seen through.</summary>
public class MotionDetectorTests
{
    private static (World, BaseStation, Terrain, int Post, double Yaw, BunkerLevel) Make()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        double yaw = Enumerable.Range(0, 16).Select(k => k * Math.Tau / 16).First(a =>
            level.Terrain.RayAll(new Vec3(level.Spawn.X, level.Spawn.Y, 0.15), new Vec3(Math.Cos(a), Math.Sin(a), 0), 3.0, null) is null);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, yaw, tofRng: new Rng(5150));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        link.Ideal = true;
        var bs = new BaseStation(new BaseStationParams { DetectMotion = true }, MapBounds.Bunker);
        link.Delivered = bs.Receive;
        // a post kept out of the way under the floor until it steps in
        int post = level.Terrain.AddCylinder(new Vec3(0, 0, -50), new Vec3(0, 0, 1), 0.2, 1.5, Materials.Unknown, "test-post");
        return (world, bs, level.Terrain, post, yaw, level);
    }

    [Fact]
    public void Standing_still_in_a_still_room_nothing_moves()
    {
        var (world, bs, _, _, _, _) = Make();
        world.Run(6);
        Assert.True(bs.FramesReceived > 60);
        Assert.Equal(0, bs.MovingSeen);
    }

    [Fact]
    public void Something_stepping_into_seen_space_is_flagged()
    {
        var (world, bs, ter, post, yaw, level) = Make();
        world.Run(4);
        var at = new Vec2(level.Spawn.X + Math.Cos(yaw) * 1.6, level.Spawn.Y + Math.Sin(yaw) * 1.6);
        ter.MovePrim(post, new Vec3(at.X, at.Y, 0.75));
        world.Run(1);
        Assert.True(bs.MovingSeen > 5, $"{bs.MovingSeen} moving returns");
        Assert.All(bs.Moving, m => Assert.True(MathUtil.Hypot(m.Point.X - at.X, m.Point.Y - at.Y) < 0.5, $"{m.Point} far from {at}"));
    }

    [Fact]
    public void Hopping_about_a_still_room_flags_almost_nothing()
    {
        var (world, bs, _, _, yaw, level) = Make();
        Hopper h = world.Robots[0];
        world.Run(1);
        foreach (double d in new[] { 1.2, 0.0, 1.2, 0.0 })
        {
            h.Assist.GoTo(level.Spawn + new Vec2(Math.Cos(yaw) * d, Math.Sin(yaw) * d), world.Time);
            for (int i = 0; i < 300 && h.Assist.State == Saltopto.Sim.Firmware.GoToState.Going; i++) world.Run(0.05);
            world.Run(1);
        }
        int returns = bs.FramesReceived * 40;
        Assert.True(bs.MovingSeen < returns / 200, $"{bs.MovingSeen} of ~{returns} returns flagged");
    }
}
