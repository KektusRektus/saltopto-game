using System;
using System.Linq;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Sensors;

/// <summary>The line laser: frames triangulate back onto the surfaces they lit; a sweep turns through its sector.</summary>
public class LaserTests
{
    private static (World, Hopper) Make(LaserParams lp)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams { Laser = lp }, new Rng(4242), level.Spawn, tofRng: new Rng(5150),
            cameraRng: new Rng(6060), laserRng: new Rng(3030));
        return (world, h);
    }

    [Fact]
    public void A_frame_triangulates_onto_the_lit_surface()
    {
        var (world, h) = Make(new LaserParams { Calibration = LaserCalibration.Perfect });
        world.Run(2);
        var pk = h.Laser!.Capture(world.Time, h);
        Assert.True(h.Laser.Stats.Lit > 100, $"lit {h.Laser.Stats.Lit}");
        var pts = LaserMap.Triangulate(pk, h.Position, h.Attitude);
        Assert.Equal(h.Laser.Stats.Lit, pts.Count);
        double[] err = pts.Select(p => h.Laser.LastHits.Min(t => (t - p).Length)).OrderBy(e => e).ToArray();
        Assert.True(err[err.Length / 2] < 0.004, $"median {err[err.Length / 2] * 1000:F1} mm");
        Assert.True(err[(int)(err.Length * 0.9)] < 0.015, $"p90 {err[(int)(err.Length * 0.9)] * 1000:F1} mm");
    }

    [Fact]
    public void A_sweep_turns_through_the_sector_and_back_and_the_base_maps_it()
    {
        var (world, h) = Make(new LaserParams { Mode = LaserMode.Cif, Sector = 30 * MathUtil.Deg });
        BunkerLevel level = BunkerGenerator.Generate(7);
        var link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        var station = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        link.Delivered = station.Receive;
        world.Run(1.5);
        double yaw0 = h.Attitude.Yaw;
        int stills = h.Camera!.Captures;
        double? T = world.StartLaser(h);
        Assert.InRange(T!.Value, 4.9, 5.1); // 60 frames at 12 fps
        Assert.Null(world.StartLaser(h));  // already sweeping
        for (int i = 0; i < 200 && h.Laser!.Busy; i++) world.Run(0.1);
        Assert.False(h.Laser!.Busy);
        Assert.InRange(h.Laser.Frames, 55, 66);
        Assert.InRange(h.Camera.Captures - stills, 0, 1); // no stills while the laser works (one right after)
        Assert.False(h.Fallen);
        Assert.True(Math.Abs(Math.IEEERemainder(h.Attitude.Yaw - yaw0, Math.Tau)) < 5 * MathUtil.Deg);
        world.Run(0.5);
        Assert.InRange(station.LaserFramesReceived, 55, 66);
        Assert.True(station.Laser.Count > 2000, $"{station.Laser.Count} cells");
    }
}
