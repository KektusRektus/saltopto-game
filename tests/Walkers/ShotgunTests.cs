using System;
using Saltopto.Sim;
using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Walkers;

/// <summary>The walker's one-shot shotgun: a hit kills the Thing for good, a miss only tells it where the walker is.</summary>
public class ShotgunTests
{
    private readonly ITestOutputHelper _out;
    public ShotgunTests(ITestOutputHelper output) => _out = output;

    /// <summary>The first bunker's spawn, the walker facing the Thing placed <paramref name="ahead"/> m in front and
    /// <paramref name="aside"/> m to its left.</summary>
    private static (World, WalkerRobot, Thing) Setup(double ahead, double aside)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        // face along the start room's longest clear line
        double yaw = 0, best = 0;
        for (int k = 0; k < 16; k++)
        {
            double a = k * Math.PI / 8;
            double free = level.Terrain.Raycast(new Vec3(level.Spawn.X, level.Spawn.Y, 0.3), new Vec3(Math.Cos(a), Math.Sin(a), 0), 20);
            if (free < 0) free = 20;
            if (free > best) { best = free; yaw = a; }
        }
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(1), level.Spawn, yaw);
        var at = new Vec2(level.Spawn.X + Math.Cos(yaw) * ahead - Math.Sin(yaw) * aside, level.Spawn.Y + Math.Sin(yaw) * ahead + Math.Cos(yaw) * aside);
        Thing th = world.AddThing(level, new Rng(2), at)!;
        world.Run(0.5);
        return (world, w, th);
    }

    [Fact]
    public void A_shot_at_the_thing_in_front_kills_it_for_good()
    {
        var (world, w, th) = Setup(3, 0);
        Vec3 v0 = w.Velocity;
        Assert.True(world.FireShotgun(w));
        Assert.True(th.Dead);
        Assert.Equal(ThingState.Dead, th.State);
        Assert.True(th.Position.Z + Thing.Height / 2 < 0.4, "a heap on the floor");
        Vec3 fwd = Mat3.FromQuat(w.Attitude) * Vec3.UnitX;
        Assert.True(Vec3.Dot(w.Velocity - v0, fwd) < -1, "the recoil shoves it back");
        Vec3 p = th.Position;
        world.Run(10);
        Assert.Equal(p, th.Position);
        Assert.Equal(0, th.Attacks);
        _out.WriteLine($"after the shot: fallen {w.Fallen}, recoveries {w.Body.Recoveries}");
        Assert.Null(world.FireShotgun(w)); // one shell
        Assert.Equal(1, w.Gun!.Fired);
    }

    [Fact]
    public void A_shot_to_the_side_misses_and_brings_it()
    {
        var (world, w, th) = Setup(1, 4);
        Assert.False(world.FireShotgun(w));
        Assert.False(th.Dead);
        world.Run(0.1);
        Assert.Equal(ThingState.Hunt, th.State);
    }

    [Fact]
    public void Out_of_range_the_pellets_fall_short()
    {
        var (world, w, th) = Setup(9.5, 0);
        Assert.False(world.FireShotgun(w));
        Assert.False(th.Dead);
    }
}
