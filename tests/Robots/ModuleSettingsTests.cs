using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Robots.Walkers;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Robots;

/// <summary>Settings belong to modules: each is changed on its own, and a module not fitted has none.</summary>
public class ModuleSettingsTests
{
    private static Terrain Flat()
    {
        var t = new Terrain(12, 0.05);
        t.BuildGrid();
        return t;
    }

    [Fact]
    public void The_hopper_lists_its_modules_and_the_led_is_set_apart_from_the_camera()
    {
        var world = new World(Flat());
        Hopper h = world.AddHopper(new HopperParams(), new Rng(1), new Vec2(0, 0), tofRng: new Rng(2), cameraRng: new Rng(3));
        ModuleSettings m = h.Modules;
        Assert.NotNull(m.Hop);
        Assert.NotNull(m.Led);
        Assert.Null(m.Laser);   // none fitted
        Assert.Null(m.Lidar);
        h.Configure(m);
        Assert.Equal(0, h.ConfigsApplied);

        h.Configure(m with { Led = m.Led! with { Brightness = 2.0, Mode = CameraLed.On } });
        Assert.Equal(2.0, h.Camera!.Params.LedK);
        Assert.Equal(CameraLed.On, h.Camera.Params.Led);
        // the camera's own settings do not carry the LED's back
        h.Configure(h.Modules with { Camera = m.Camera! with { Period = 2 } });
        Assert.Equal(2, h.Camera.Params.Period);
        Assert.Equal(2.0, h.Camera.Params.LedK);
        Assert.Equal(2, h.ConfigsApplied);
    }

    [Fact]
    public void The_walker_switches_its_lidar_off_and_saves_its_power()
    {
        var world = new World(Flat());
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(1), new Vec2(0, 0), 0, tofRng: new Rng(2), cameraRng: new Rng(3), lidarRng: new Rng(4));
        world.Run(1);
        ModuleSettings m = w.Modules;
        Assert.Null(m.Hop);
        Assert.NotNull(m.Lidar);
        double before = w.Power.Total;
        int packets = w.Lidar!.Packets;
        Assert.True(packets > 0);
        w.Configure(m with { Lidar = m.Lidar! with { On = false } });
        world.Run(1);
        Assert.Equal(packets, w.Lidar.Packets);
        Assert.True(w.Power.Total < before - 4);
        Assert.Equal(1, w.ConfigsApplied);
    }

    [Fact]
    public void A_brighter_led_costs_more_and_is_seen_from_further()
    {
        var dim = new LedParams { Brightness = 0.4 };
        var bright = new LedParams { Brightness = 2.0 };
        Assert.True(bright.Power(0.6) > new LedParams().Power(0.6));
        Assert.Equal(0.6, new LedParams().Power(0.6), 12); // the default is the hardware's figure
        Assert.Equal(10, new LedParams().SeenRange, 12);
        Assert.True(bright.SeenRange > 14 && dim.SeenRange < 7);
    }

    [Fact]
    public void The_walkers_camera_takes_stills_at_its_new_period()
    {
        var world = new World(Flat());
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(1), new Vec2(0, 0), 0, tofRng: new Rng(2), cameraRng: new Rng(3));
        world.Run(2);
        w.Configure(w.Modules with { Camera = w.Modules.Camera! with { Period = 0.5 } });
        int before = w.Camera!.Captures;
        world.Run(4);
        Assert.InRange(w.Camera.Captures - before, 7, 9);
    }
}
