using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Levels;

/// <summary>Rebar pits: dug only when asked, away from the start, closed to the Thing; a hopper that drops in is caught.</summary>
public class RebarPitTests
{
    [Fact]
    public void No_pits_unless_asked_and_the_rest_of_the_bunker_is_unchanged()
    {
        BunkerLevel plain = BunkerGenerator.Generate(5), pitted = BunkerGenerator.Generate(5, new BunkerOptions(Pits: 2));
        Assert.Empty(plain.Pits);
        Assert.Equal(2, pitted.Pits.Count);
        Assert.Equal(plain.Spawn, pitted.Spawn);
        Assert.Equal(plain.Rooms.Count, pitted.Rooms.Count);
        Assert.Equal(plain.Terrain.Prims.Count(p => p.Kind != "rebar"), pitted.Terrain.Prims.Count(p => p.Kind != "rebar"));
        Assert.True(pitted.Terrain.Prims.Count(p => p.Kind == "rebar") >= 2 * 10);
    }

    [Fact]
    public void Pits_are_deep_closed_and_never_in_the_start_room()
    {
        for (int seed = 1; seed <= 10; seed++)
        {
            BunkerLevel l = BunkerGenerator.Generate(seed, new BunkerOptions(Pits: 3));
            Room start = l.Rooms[l.StartRoom];
            foreach (Pit p in l.Pits)
            {
                Assert.True(l.Terrain.Height(p.Center.X, p.Center.Y) < -0.45);
                Assert.False(System.Math.Abs(p.Center.X - start.Center.X) < start.Width / 2 && System.Math.Abs(p.Center.Y - start.Center.Y) < start.Depth / 2);
                double o = l.Terrain.Origin;
                int i = (int)System.Math.Floor((p.Center.X - o) / l.OpenCell), j = (int)System.Math.Floor((p.Center.Y - o) / l.OpenCell);
                Assert.False(l.Open[j * l.OpenN + i]);
            }
            var cab = new Saltopto.Sim.Missions.Mission(l, new Rng(seed)).Cabinet;
            Assert.DoesNotContain(l.Pits, p => p.Contains((cab.X0 + cab.X1) / 2, (cab.Y0 + cab.Y1) / 2, 0.3));
        }
    }

    [Fact]
    public void A_hopper_dropped_into_a_pit_is_caught()
    {
        BunkerLevel l = BunkerGenerator.Generate(5, new BunkerOptions(Pits: 1));
        Pit pit = l.Pits[0];
        var world = new World(l.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(1), pit.Center);
        world.Run(3);
        Assert.True(h.Trapped);
        Assert.False(h.Armed);

        var world2 = new World(l.Terrain);
        Hopper free = world2.AddHopper(new HopperParams(), new Rng(1), l.Spawn);
        world2.Run(3);
        Assert.False(free.Trapped);
    }
}
