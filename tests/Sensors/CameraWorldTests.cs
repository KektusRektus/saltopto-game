using System.Collections.Generic;
using System.Linq;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Sensors;

/// <summary>The camera in the world: the ESP32 times its stills, they cross the radio and the base station keeps them.</summary>
public class CameraWorldTests
{
    private readonly ITestOutputHelper _out;
    public CameraWorldTests(ITestOutputHelper output) => _out = output;

    private static (World World, Hopper Robot, BaseStation Base, BunkerLevel Level, List<CameraStill> Taken) Setup()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150), cameraRng: new Rng(6060));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        var bs = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        link.Delivered = bs.Receive;
        link.CorrectionSource = () => bs.Correction;
        var taken = new List<CameraStill>();
        world.CameraStillTaken += (_, s) => taken.Add(s);
        return (world, h, bs, level, taken);
    }

    [Fact]
    public void Standing_robot_sends_a_still_every_second()
    {
        var (world, h, bs, _, taken) = Setup();
        double peak = 0;
        for (int i = 0; i < 5000; i++)
        {
            world.Run(0.001);
            peak = System.Math.Max(peak, h.Power.Camera);
        }
        _out.WriteLine($"{taken.Count} stills, {bs.Photos.Count} received, gain {taken[^1].Gain:F3}, led {taken[^1].Led}, peak camera power {peak:F2} W");
        Assert.InRange(taken.Count, 4, 5);
        Assert.All(taken, s => Assert.False(s.AtApex));
        Assert.True(taken.All(s => s.Led)); // dark bunker: the LED lights the scene
        Assert.InRange(bs.Photos.Count, taken.Count - 1, taken.Count); // the last may still be on the air
        Photo p = bs.Photos[0];
        Assert.True((p.Position - h.Position).Length < 0.05, $"photo pose {p.Position} vs robot {h.Position}");
        Assert.Equal(80 * 60 * 3, p.Packet.Thumb.Length);
        Assert.True(p.Packet.Thumb.Any(b => b > 40), "the LED lights something");
        Assert.Equal(0.08 + 0.45 + 0.6, peak, 9); // idle + active + LED while grabbing
        Assert.Equal(0.08, h.Power.Camera, 9);    // idle between stills
    }

    [Fact]
    public void Hopping_robot_takes_its_stills_at_the_apex()
    {
        var (world, h, bs, level, taken) = Setup();
        world.Run(1);
        int before = taken.Count;
        h.Assist.GoTo(level.Spawn + new Vec2(0, 1.5), world.Time);
        for (int i = 0; i < 200 && h.Assist.State == GoToState.Going; i++) world.Run(0.05);
        var hopping = taken.Skip(before).Where(s => s.AtApex).ToList();
        _out.WriteLine($"{taken.Count - before} stills while going, {hopping.Count} at the apex, heights {string.Join(" ", hopping.Select(s => s.HeightAboveFoot.ToString("F2")))}");
        Assert.NotEmpty(hopping);
        Assert.All(hopping, s => Assert.True(s.BlurPx < h.Params.Camera.MaxBlur * 1.5, $"blur {s.BlurPx:F2} px"));
        Assert.False(h.Fallen);
    }

    [Fact]
    public void Without_a_camera_nothing_changes()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        world.Run(2);
        Assert.Null(h.Camera);
        Assert.False(h.Input.CameraDue);
        Assert.Equal(0.08, h.Power.Camera, 9);
    }
}
