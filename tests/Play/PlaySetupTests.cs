using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Play;
using Xunit;

namespace Saltopto.Tests.Play;

/// <summary>The Play menu's settings: bunker size, debris and difficulty, each independent.</summary>
public class PlaySetupTests
{
    private static int Count(BunkerLevel l, string kind) => l.Terrain.Prims.Count(p => p.Kind == kind);

    [Fact]
    public void Default_options_make_the_reference_bunker()
    {
        BunkerLevel a = BunkerGenerator.Generate(11), b = BunkerGenerator.Generate(11, (PlaySetup.Default() with { Pits = PitLevel.None }).Bunker);
        Assert.Equal(a.Terrain.Size, b.Terrain.Size);
        Assert.Equal(a.Terrain.Prims.Count, b.Terrain.Prims.Count);
        Assert.Equal(a.Spawn, b.Spawn);
    }

    [Fact]
    public void The_unit_is_the_hopper_by_default_and_does_not_change_the_bunker()
    {
        PlaySetup d = PlaySetup.Default(5), w = d with { Unit = UnitKind.Quadruped };
        Assert.Same(UnitKind.Hopper, d.Unit);
        Assert.True(w.Unit.Walker);
        Assert.Equal(d.Bunker, w.Bunker);
    }

    [Fact]
    public void The_walker_stands_at_the_bunker_spawn_and_walks_off()
    {
        BunkerLevel level = BunkerGenerator.Generate(7, PlaySetup.Default(7).Bunker);
        var world = new World(level.Terrain);
        var w = world.AddWalker(new Saltopto.Sim.Robots.Walkers.WalkerParams(), new Rng(1), level.Spawn);
        world.Run(1);
        w.Input.Velocity = new Vec2(0.1, 0);
        world.Run(4);
        Assert.False(w.Fallen);
        Assert.True(MathUtil.Hypot(w.Position.X - level.Spawn.X, w.Position.Y - level.Spawn.Y) > 0.1);
    }

    [Theory]
    [InlineData(4, 20.0)]
    [InlineData(7, 32.0)]
    public void Size_sets_rooms_and_terrain(int rooms, double size)
    {
        BunkerLevel l = BunkerGenerator.Generate(3, new BunkerOptions(rooms));
        Assert.Equal(size, l.Terrain.Size, 6);
        Assert.Equal(rooms * rooms, l.Rooms.Count);
        Assert.All(l.Rooms, r => Assert.InRange(r.Center.X, -size / 2, size / 2));
    }

    [Fact]
    public void More_debris_means_more_slabs_and_rubble()
    {
        int light = 0, heavy = 0;
        for (int s = 1; s <= 6; s++)
        {
            BunkerLevel l = BunkerGenerator.Generate(s, new BunkerOptions(Debris: 0.35)), h = BunkerGenerator.Generate(s, new BunkerOptions(Debris: 2.2));
            light += Count(l, "slab") + Count(l, "rubble");
            heavy += Count(h, "slab") + Count(h, "rubble");
        }
        Assert.True(heavy > light * 2, $"light {light}, heavy {heavy}");
    }

    [Fact]
    public void Harder_things_are_faster_and_come_back_sooner()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var calm = new World(level.Terrain).AddThing(level, new Rng(5), p: Difficulty.Calm.Thing)!;
        BunkerLevel level2 = BunkerGenerator.Generate(7);
        var dread = new World(level2.Terrain).AddThing(level2, new Rng(5), p: Difficulty.Dread.Thing)!;
        Assert.True(dread.AttackAfter < calm.AttackAfter);
        Assert.Equal(1.3, dread.Params.Speed);
    }

    [Fact]
    public void Several_things_take_different_rooms()
    {
        BunkerLevel level = BunkerGenerator.Generate(7, new BunkerOptions(7));
        var world = new World(level.Terrain);
        var rng = new Rng(5);
        Thing a = world.AddThing(level, rng)!, b = world.AddThing(level, rng)!, c = world.AddThing(level, rng)!;
        Assert.Equal(3, world.Things.Count);
        Assert.True(MathUtil.Hypot(a.Position.X - b.Position.X, a.Position.Y - b.Position.Y) > 1);
        Assert.True(MathUtil.Hypot(c.Position.X - b.Position.X, c.Position.Y - b.Position.Y) > 1);
    }

    [Theory]
    [InlineData(4)]
    [InlineData(7)]
    public void Every_size_gets_a_mission_cabinet(int rooms)
    {
        for (int seed = 1; seed <= 8; seed++)
        {
            BunkerLevel l = BunkerGenerator.Generate(seed, new BunkerOptions(rooms, 2.2));
            _ = new Saltopto.Sim.Missions.Mission(l, new Rng(seed));
            Assert.Equal(1, Count(l, "cabinet"));
        }
    }
}
