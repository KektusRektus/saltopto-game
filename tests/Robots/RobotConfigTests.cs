using System.Collections.Generic;
using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Robots;

/// <summary>The operator changes settings on a running robot (<see cref="Hopper.Configure"/>).</summary>
public class RobotConfigTests
{
    private static (World, Hopper, List<double> Tof, List<double> Cam) Make()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150), cameraRng: new Rng(6060));
        var tof = new List<double>();
        var cam = new List<double>();
        world.TofFrameReady += (_, f) => tof.Add(f.Time);
        world.CameraStillTaken += (_, s) => cam.Add(s.Time);
        return (world, h, tof, cam);
    }

    [Fact]
    public void Sensor_settings_take_effect_while_running()
    {
        var (world, h, tof, cam) = Make();
        world.Run(3);
        int tofBefore = tof.Count, camBefore = cam.Count;
        h.Configure(h.Config with { Tof = h.Config.Tof with { Zones = 4 }, Camera = h.Config.Camera with { Period = 2, Resolution = CameraResolution.Qvga } });
        Assert.Equal(1, h.ConfigsApplied);
        world.Run(4);
        double tofRate = (tof.Count - tofBefore) / 4.0;
        Assert.InRange(tofRate, 55, 61);                    // 4x4 runs at 60 Hz (8x8: 15 Hz)
        Assert.Equal(4, h.Tof!.Last!.Zones);
        Assert.InRange(cam.Count - camBefore, 2, 3);         // a still every 2 s instead of every 1 s
        Assert.Equal(320, h.Camera!.Last!.Width);
        Assert.Equal(h.Params.PowerTof, TofOptics.Power(h.Params.Tof)); // the dToF's power follows its settings
        Assert.False(h.Fallen);
    }

    [Fact]
    public void The_same_settings_change_nothing()
    {
        var (w1, h1, _, _) = Make();
        var (w2, h2, _, _) = Make();
        w1.Run(1);
        w2.Run(1);
        h2.Configure(h2.Config);
        Assert.Equal(0, h2.ConfigsApplied);
        foreach (var (w, h) in new[] { (w1, h1), (w2, h2) })
        {
            h.Input.Stick = new Vec2(0.6, 0);
            w.Run(3);
        }
        Assert.Equal(h1.Position, h2.Position);
        Assert.Equal(h1.Camera!.Captures, h2.Camera!.Captures);
    }

    [Fact]
    public void Only_operator_settings_change()
    {
        var (_, h, _, _) = Make();
        HopperParams before = h.Params;
        h.Configure(new RobotConfig { Gait = Gait.Stop, ScanSpin = 1, ScanRate = 2, AssistFacesTarget = true, AdaptiveLean = false });
        HopperParams after = h.Params;
        Assert.Equal(Gait.Stop, after.Gait);
        Assert.Equal(1, after.ScanSpin);
        // the hardware is untouched
        Assert.Equal(before with { Gait = after.Gait, ScanSpin = 1, ScanRate = 2, AssistFacesTarget = true, AdaptiveLean = false }, after);
    }

    [Fact]
    public void Commands_need_the_radio()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        var link = world.FitRadio(h, new Sim.Radio.LinkParams(), new Rng(777), level.Base);
        world.Run(1);
        int ok = Enumerable.Range(0, 20).Count(_ => link.SendCommand());
        Assert.Equal(20, link.CommandsSent);
        Assert.Equal(ok, link.CommandsReceived);
        Assert.True(ok >= 18, $"{ok}/20 through next to the base"); // strong signal at the start
    }
}
