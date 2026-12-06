using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Xunit;

namespace Saltopto.Tests.Radio;

/// <summary>Relays the robot drops behind itself carry the signal round corners.</summary>
public class RelayTests
{
    [Fact]
    public void A_relay_carries_the_signal_where_the_base_cannot_reach()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var link = new RadioLink(new LinkParams { FadingSigma = 0 }, level.Terrain, new Rng(1), level.Base);
        Vec3 At(Room r) => new(r.Center.X, r.Center.Y, level.Terrain.Height(r.Center.X, r.Center.Y) + 0.1);
        double Rssi(Vec3 p) { link.UpdateChannel(0, p); return link.Rssi; }
        // a room the base reaches, and a dead room that room can see
        var pair = (from a in level.Rooms from b in level.Rooms
                    where Rssi(At(a)) > -80 && Rssi(At(b)) < -95 && link.Hop(At(b) + new Vec3(0, 0, 0.08), At(a) with { Z = At(a).Z - 0.04 }, true).Rssi > -75
                    select (a, b)).FirstOrDefault();
        Assert.NotNull(pair.a);
        Assert.True(link.DropRelay(At(pair.a)));
        Assert.True(Rssi(At(pair.b)) > -92, $"rssi {link.Rssi} behind the relay");
        Assert.NotEqual(0, link.Via);
    }

    [Fact]
    public void Only_the_relays_carried_can_be_dropped()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var link = new RadioLink(new LinkParams { MaxRelays = 2 }, level.Terrain, new Rng(1), level.Base);
        var p = new Vec3(level.Spawn.X, level.Spawn.Y, 0.1);
        Assert.True(link.DropRelay(p));
        Assert.True(link.DropRelay(p));
        Assert.False(link.DropRelay(p));
        Assert.Equal(0, link.RelaysLeft);
        Assert.Equal(2, link.RelayVersion);
    }
}
