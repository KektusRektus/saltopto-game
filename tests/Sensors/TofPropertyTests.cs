using System;
using System.Collections.Generic;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;
using Xunit;

namespace Saltopto.Tests.Sensors;

/// <summary>The dToF sensor fitted to a hopper in a world: frame rate, plausible frames, independent random streams.</summary>
public class TofPropertyTests
{
    private static (World, Hopper, List<TofFrame>) Make(int levelSeed, bool withTof, Vec2 stick)
    {
        BunkerLevel level = BunkerGenerator.Generate(levelSeed);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: withTof ? new Rng(5150) : null);
        h.Input.Stick = stick;
        var frames = new List<TofFrame>();
        world.TofFrameReady = (_, f) => frames.Add(f);
        return (world, h, frames);
    }

    [Fact]
    public void Frames_come_at_15_Hz()
    {
        var (world, _, frames) = Make(7, true, new Vec2(0, 0));
        world.Run(2);
        Assert.InRange(frames.Count, 29, 30);
        for (int i = 1; i < frames.Count; i++) Assert.InRange(frames[i].Time - frames[i - 1].Time, 1.0 / 15, 1.0 / 15 + 2 * World.Dt);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(7)]
    [InlineData(42)]
    public void Frames_are_plausible_while_hopping(int levelSeed)
    {
        var (world, _, frames) = Make(levelSeed, true, new Vec2(0.6, 0));
        world.Run(5);
        Assert.NotEmpty(frames);
        int valid = 0;
        foreach (TofFrame f in frames)
        {
            Assert.Equal(f.Zones * f.Zones, f.Ranges.Length);
            for (int k = 0; k < f.Ranges.Length; k++)
            {
                if (f.Valid[k] == 0) { Assert.Equal(0, f.TargetCount[k]); continue; }
                valid++;
                Assert.InRange(f.Ranges[k], 0.02f, 4.0f);
                Assert.InRange((int)f.TargetCount[k], 1, TofFrame.MaxTargets);
                // the range is the weighted mean of the first target's returns: never (beyond noise) closer than the
                // closest thing any sub-ray of the zone hit
                var hit = new Vec3(f.TrueHits[k * 3], f.TrueHits[k * 3 + 1], f.TrueHits[k * 3 + 2]);
                Assert.True(f.Ranges[k] > (hit - f.TrueOrigin).Length - 0.15, $"zone {k}: range {f.Ranges[k]} vs closest hit {(hit - f.TrueOrigin).Length}");
                for (int t = 1; t < f.TargetCount[k]; t++)
                    Assert.True(f.TargetDistance[k * TofFrame.MaxTargets + t] > f.TargetDistance[k * TofFrame.MaxTargets + t - 1] - 0.3f);
            }
        }
        Assert.True(valid > frames.Count * 20, $"only {valid} valid zones in {frames.Count} frames");
    }

    [Fact]
    public void Fitting_the_sensor_does_not_change_the_robot()
    {
        // one random stream per subsystem: the sensor's draws must not shift the IMU noise
        var (a, ha, _) = Make(7, true, new Vec2(0.6, 0));
        var (b, hb, _) = Make(7, false, new Vec2(0.6, 0));
        a.Run(3);
        b.Run(3);
        Assert.Equal(hb.Position, ha.Position);
        Assert.Equal(hb.Attitude, ha.Attitude);
    }

    [Fact]
    public void Same_seeds_give_the_same_frames()
    {
        var (a, _, fa) = Make(7, true, new Vec2(0.6, 0));
        var (b, _, fb) = Make(7, true, new Vec2(0.6, 0));
        a.Run(2);
        b.Run(2);
        Assert.Equal(fa.Count, fb.Count);
        for (int i = 0; i < fa.Count; i++)
        {
            Assert.Equal(fa[i].Ranges, fb[i].Ranges);
            Assert.Equal(fa[i].TargetSigma, fb[i].TargetSigma);
        }
    }

    [Fact]
    public void Power_follows_the_setup()
    {
        Assert.Equal(new HopperParams().PowerTof, TofOptics.Power(new TofParams()));
        // continuous ranging integrates the whole period: more power, more range, less noise
        TofOptics auto = TofOptics.From(new TofParams { AmbientRange = 2 }), cont = TofOptics.From(new TofParams { AmbientRange = 2, Mode = TofRangingMode.Continuous });
        Assert.True(TofOptics.Power(new TofParams { Mode = TofRangingMode.Continuous }) > TofOptics.Power(new TofParams()));
        Assert.True(cont.Range > auto.Range);
        Assert.True(cont.NoiseK < auto.NoiseK);
    }
}
