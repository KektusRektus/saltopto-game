using System;
using Saltopto.Sim;
using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Creatures;

/// <summary>The Thing: still while watched, walks the open cells to the robot, knocks it over; the strobe drives it off.</summary>
public class ThingTests
{
    /// <summary>A world with a robot (no sensors unless asked) and the Thing <paramref name="distance"/> from it, in
    /// open space with a clear line between them.</summary>
    private static (World, Hopper, Thing, BunkerLevel) Make(double distance, bool sensors = false)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: sensors ? new Rng(5150) : null);
        world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        Vec3 from = new(level.Spawn.X, level.Spawn.Y, 0.3);
        for (int k = 0; k < 64; k++)
        {
            double a = k * Math.Tau / 64;
            var at = new Vec2(level.Spawn.X + Math.Cos(a) * distance, level.Spawn.Y + Math.Sin(a) * distance);
            Vec3 to = new Vec3(at.X, at.Y, 0.3) - from;
            if (level.Terrain.RayAll(from, to * (1 / to.Length), distance + 0.4, null) is not null) continue; // wall in between or right behind
            return (world, h, world.AddThing(level, new Rng(99), at)!, level);
        }
        throw new InvalidOperationException("no open spot");
    }

    private static double Gap(Thing th, Hopper h) => MathUtil.Hypot(th.Position.X - h.Position.X, th.Position.Y - h.Position.Y);

    [Fact]
    public void It_walks_to_the_robot_when_nobody_looks()
    {
        var (world, h, th, _) = Make(2.5);
        double d0 = Gap(th, h);
        world.Run(2);
        Assert.Equal(ThingState.Stalking, th.State);
        Assert.InRange(d0 - Gap(th, h), 0.6, 0.95); // 0.45 m/s
    }

    [Fact]
    public void It_does_not_move_while_watched()
    {
        var (world, h, th, _) = Make(2.5);
        Vec3 p0 = th.Position;
        for (int i = 0; i < 20; i++)
        {
            th.Seen(th.Position, world.Time);
            world.Run(0.1);
        }
        Assert.Equal(p0, th.Position);
        Assert.Equal(1, th.SeenCount);
        Assert.Equal(ThingState.Watched, th.State);
    }

    [Fact]
    public void The_dtof_sees_it_and_holds_it_still()
    {
        var (world, h, th, _) = Make(1.2, sensors: true);
        world.Run(3);
        Assert.True(th.SeenCount > 0 || th.Attacks > 0, "never seen by the dToF");
    }

    [Fact]
    public void Close_enough_it_knocks_the_robot_over_and_jams_the_radio()
    {
        var (world, h, th, _) = Make(1.0);
        for (int i = 0; i < 60 && th.Attacks == 0; i++) world.Run(0.1);
        Assert.Equal(1, th.Attacks);
        Assert.True(h.Radio!.JamUntil > world.Time);
        Assert.True(Gap(th, h) > 5, $"still {Gap(th, h):F1} m away");
        Assert.NotEqual(ThingState.Stalking, th.State);
        world.Run(1);
        Assert.True(h.Radio.Rssi < -100);
        Assert.True(h.Velocity.Length > 0.2 || h.Fallen);
    }

    [Fact]
    public void The_strobe_freezes_it_then_drives_it_away()
    {
        var (world, h, th, _) = Make(2.0);
        world.Run(0.2);
        Assert.True(world.FireStrobe(h));
        Assert.False(world.FireStrobe(h)); // recharging
        Vec3 p0 = th.Position;
        world.Run(1.0);
        Assert.Equal(ThingState.Stunned, th.State);
        Assert.Equal(p0, th.Position);
        double d0 = Gap(th, h);
        world.Run(4);
        Assert.Equal(ThingState.Fleeing, th.State);
        Assert.True(Gap(th, h) > d0 + 1.5, $"{d0:F2} -> {Gap(th, h):F2}");
        Assert.Equal(0, th.Attacks);
        world.Run(2);
        Assert.True(world.FireStrobe(h)); // charged again after 6 s
    }

    [Fact]
    public void Charging_the_strobe_costs_power()
    {
        var (world, h, _, _) = Make(3.0);
        world.Run(0.5);
        double before = h.Power.Camera;
        world.FireStrobe(h);
        world.Run(0.1);
        Assert.InRange(h.Power.Camera - before, 0.7, 2);
    }

    [Fact]
    public void A_new_world_on_the_same_level_reuses_the_thing()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        int prims = level.Terrain.Prims.Count;
        for (int i = 0; i < 3; i++)
        {
            var world = new World(level.Terrain);
            world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn);
            Assert.NotNull(world.AddThing(level, new Rng(99)));
        }
        Assert.Equal(prims + 1, level.Terrain.Prims.Count);
    }
}
