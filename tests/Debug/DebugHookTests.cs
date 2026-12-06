using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Debug;

/// <summary>The debug switches of the operator terminal: an ideal radio and a battery that never drains.</summary>
public class DebugHookTests
{
    [Fact]
    public void An_ideal_link_reaches_through_walls_far_from_the_base()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        // somewhere far away, behind walls: the real channel is dead there
        Vec3 far = new(level.Base.X + 60, level.Base.Y + 60, 0.3);
        link.UpdateChannel(0, far);
        Assert.True(link.Rssi < -92, $"rssi {link.Rssi}: pick a place further away");
        Assert.Equal(0, Enumerable.Range(0, 10).Count(_ => link.SendCommand()));

        link.Ideal = true;
        link.UpdateChannel(0.05, far);
        Assert.Equal(-40, link.Rssi);
        Assert.Equal(0, link.PacketErrorRate);
        Assert.Equal(10, Enumerable.Range(0, 10).Count(_ => link.SendCommand()));

        link.Ideal = false;
        link.UpdateChannel(0.1, far);
        Assert.True(link.Rssi < -92);
    }

    [Fact]
    public void An_infinite_battery_keeps_its_charge_but_counts_the_use()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        h.Battery.Infinite = true;
        world.Run(3);
        Assert.Equal(1.0, h.Battery.Soc);
        Assert.True(h.Battery.UsedMah > 0);
        h.Battery.Infinite = false;
        world.Run(1);
        Assert.True(h.Battery.Soc < 1.0);
    }
}
