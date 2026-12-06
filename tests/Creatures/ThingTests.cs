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
    /// <summary>A world with a robot (no sensors) and the Thing <paramref name="distance"/> from it in open space,
    /// with (<paramref name="sight"/>) or without a clear line between them.</summary>
    private static (World, Hopper, Thing, BunkerLevel) Make(double distance, bool sight = true)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn);
        world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        Vec3 from = new(level.Spawn.X, level.Spawn.Y, 0.3);
        int n = level.OpenN;
        double g = level.OpenCell, o = level.Terrain.Origin;
        for (int k = 0; k < 128; k++)
        {
            double a = k * Math.Tau / 128;
            var at = new Vec2(level.Spawn.X + Math.Cos(a) * distance, level.Spawn.Y + Math.Sin(a) * distance);
            int i = (int)Math.Floor((at.X - o) / g), j = (int)Math.Floor((at.Y - o) / g);
            if (!level.Open[j * n + i] || level.Terrain.SolidAt(new Vec3(at.X, at.Y, 0.75))) continue;
            Vec3 to = new Vec3(at.X, at.Y, 1.0) - from;
            bool clear = level.Terrain.RayAll(from, to * (1 / to.Length), to.Length, null) is null;
            if (clear != sight) continue;
            return (world, h, world.AddThing(level, new Rng(99), at)!, level);
        }
        throw new InvalidOperationException("no spot");
    }

    private static double Gap(Thing th, Hopper h) => MathUtil.Hypot(th.Position.X - h.Position.X, th.Position.Y - h.Position.Y);

    [Fact]
    public void Knowing_nothing_it_roams()
    {
        var (world, h, th, _) = Make(4.0, sight: false);
        Vec3 p0 = th.Position;
        world.Run(10);
        Assert.Equal(ThingState.Roam, th.State);
        Assert.True((th.Position - p0).Length > 1, "did not wander");
    }

    [Fact]
    public void A_hop_it_hears_makes_it_hunt()
    {
        var (world, h, th, _) = Make(2.0, sight: false); // through a wall: heard up to half the range
        world.Run(0.3);
        h.Input.Jump = true;
        for (int i = 0; i < 40 && th.State == ThingState.Roam; i++) world.Run(0.1);
        h.Input.Jump = false;
        Assert.True(h.Hops > 0, "no hop");
        Assert.Equal(ThingState.Hunt, th.State);
        Assert.True(MathUtil.Hypot(th.Goal!.Value.X - h.Position.X, th.Goal.Value.Y - h.Position.Y) < 0.5);
    }

    [Fact]
    public void In_sight_it_stalks_keeps_its_distance_and_peeks()
    {
        var (world, h, th, _) = Make(4.0);
        th.AttackAfter = 1000;
        world.Run(0.1);
        Assert.Equal(ThingState.Stalk, th.State);
        int toggles = 0;
        bool was = th.Peeking;
        double closest = 99;
        for (int i = 0; i < 300; i++)
        {
            world.Run(0.1);
            if (th.Peeking != was) { toggles++; was = th.Peeking; }
            closest = Math.Min(closest, Gap(th, h));
        }
        Assert.Equal(ThingState.Stalk, th.State);
        Assert.Equal(0, th.Attacks);
        Assert.True(closest > 1.6, $"came to {closest:F2} m");
        Assert.True(toggles >= 3, $"{toggles} hide/peek changes");
    }

    [Fact]
    public void After_stalking_it_attacks_then_keeps_away()
    {
        var (world, h, th, _) = Make(3.0);
        th.AttackAfter = 3;
        for (int i = 0; i < 300 && th.Attacks == 0; i++) world.Run(0.1);
        Assert.Equal(1, th.Attacks);
        Assert.True(h.Radio!.JamUntil > world.Time);
        Assert.Equal(ThingState.Fleeing, th.State);
        world.Run(8);
        Assert.True(Gap(th, h) > 3, $"only {Gap(th, h):F1} m away after fleeing");
        world.Run(40);
        Assert.Equal(1, th.Attacks); // a long rest before the next time
        Assert.NotEqual(ThingState.Attack, th.State);
    }

    [Fact]
    public void It_commits_to_an_attack_about_twenty_seconds_before_the_hit()
    {
        var (world, h, th, _) = Make(3.0);
        th.AttackAfter = 30;
        double? warned = null, planned = null;
        for (int i = 0; i < 700 && th.Attacks == 0; i++)
        {
            world.Run(0.1);
            if (warned is null && th.StrikeAt is double at) { warned = world.Time; planned = at; }
        }
        Assert.Equal(1, th.Attacks);
        Assert.NotNull(warned);
        double lead = world.Time - warned!.Value;
        Assert.InRange(lead, Thing.StrikeLead - 3, Thing.StrikeLead + 6);
        Assert.InRange(world.Time - planned!.Value, -3, 6);
        Assert.Null(th.StrikeAt); // done: fleeing
    }

    [Fact]
    public void The_strobe_freezes_it_then_drives_it_away()
    {
        var (world, h, th, _) = Make(2.5);
        th.AttackAfter = 1000;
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
        world.Run(2);
        Assert.True(world.FireStrobe(h)); // charged again after 6 s
        world.Run(20);
        Assert.Equal(0, th.Attacks);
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
