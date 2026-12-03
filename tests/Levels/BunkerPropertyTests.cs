using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Levels;
using Xunit;

namespace Saltopto.Tests.Levels;

public class BunkerPropertyTests
{
    public static IEnumerable<object[]> ManySeeds() => Enumerable.Range(0, 20).Select(s => new object[] { s * 37 + 3 });

    [Theory]
    [MemberData(nameof(ManySeeds))]
    public void Every_room_is_reachable_from_the_start_room(int seed)
    {
        BunkerLevel level = BunkerGenerator.Generate(seed);
        int n = level.OpenN;
        double o = level.Terrain.Origin, g = level.OpenCell;
        int Cell(Vec2 p) => (int)Math.Floor((p.Y - o) / g) * n + (int)Math.Floor((p.X - o) / g);

        // Flood fill over open cells from the start room's centre (4-connected).
        var reached = new bool[n * n];
        var queue = new Queue<int>();
        int start = Cell(level.Rooms[level.StartRoom].Center);
        Assert.True(level.Open[start]);
        reached[start] = true;
        queue.Enqueue(start);
        while (queue.Count > 0)
        {
            int k = queue.Dequeue(), i = k % n, j = k / n;
            foreach (int nk in new[] { k - 1, k + 1, k - n, k + n })
            {
                int ni = nk % n, nj = nk / n;
                if (nk < 0 || nk >= n * n || Math.Abs(ni - i) + Math.Abs(nj - j) != 1) continue;
                if (level.Open[nk] && !reached[nk]) { reached[nk] = true; queue.Enqueue(nk); }
            }
        }
        foreach (Room r in level.Rooms) Assert.True(reached[Cell(r.Center)], $"room ({r.I},{r.J}) not reachable");
    }

    [Theory]
    [MemberData(nameof(ManySeeds))]
    public void Spawn_is_free_space_on_the_floor(int seed)
    {
        BunkerLevel level = BunkerGenerator.Generate(seed);
        Terrain t = level.Terrain;
        double floor = t.Height(level.Spawn.X, level.Spawn.Y);
        Assert.InRange(floor, -0.05, 0.05);
        Assert.False(t.SolidAt(new Vec3(level.Spawn.X, level.Spawn.Y, floor + 0.1)));
        // Looking straight up from the spawn hits something no higher than the ceiling.
        double up = t.Raycast(new Vec3(level.Spawn.X, level.Spawn.Y, 0.2), Vec3.UnitZ, 5);
        Assert.InRange(up, 0.1, BunkerGenerator.WallHeight);
    }

    [Fact]
    public void Same_seed_gives_identical_level_and_different_seeds_differ()
    {
        BunkerLevel a = BunkerGenerator.Generate(5), b = BunkerGenerator.Generate(5), c = BunkerGenerator.Generate(6);
        Assert.Equal(a.Terrain.Heights, b.Terrain.Heights);
        Assert.Equal(a.Open, b.Open);
        Assert.Equal(a.Terrain.Prims.Select(p => p.Center), b.Terrain.Prims.Select(p => p.Center));
        Assert.NotEqual(a.Open, c.Open);
    }

    [Fact]
    public void Moving_a_prim_updates_collision_queries()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        Terrain t = level.Terrain;
        var here = new Vec3(level.Spawn.X, level.Spawn.Y, 0.5);
        int thing = t.AddCylinder(here, Vec3.UnitZ, 0.2, 1.0, Materials.Unknown, "thing");
        Assert.True(t.SolidAt(here));
        Assert.True(t.TopAt(here.X, here.Y) < 0.1); // topAt ignores the Thing

        var there = new Vec3(here.X + 0.5, here.Y, 0.5);
        t.MovePrim(thing, there);
        Assert.False(t.SolidAt(here));
        Assert.True(t.SolidAt(there));
        Assert.Equal(there, t.Prims[thing].Center);
    }

    [Fact]
    public void Contact_normal_points_out_of_the_wall()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        Terrain t = level.Terrain;
        Prim wall = t.Prims.First(p => p.Kind == "wall");
        // A point just inside the wall's +x face.
        var p = new Vec3(wall.Center.X + wall.HalfExtents.X - 0.01, wall.Center.Y, 1.0);
        Contact? c = t.Contact(p);
        Assert.NotNull(c);
        Assert.InRange(c!.Value.Depth, 0.0099, 0.0101);
        Assert.Equal(new Vec3(1, 0, 0), c.Value.Normal);
    }
}
