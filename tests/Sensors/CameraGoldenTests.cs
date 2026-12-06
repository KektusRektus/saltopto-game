using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Sensors;
using Saltopto.Tests.Golden;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Sensors;

/// <summary>
/// The ESP32-CAM against the JS reference run in isolation with its own rng (golden file cam_bunker7_rng6060,
/// tools/golden/export.js section 12): five stills from scripted poses with one camera, so the auto exposure carries
/// over from one to the next.
/// </summary>
public class CameraGoldenTests
{
    private readonly ITestOutputHelper _out;
    public CameraGoldenTests(ITestOutputHelper output) => _out = output;

    internal sealed record Case(JsonElement Ref, CameraStill Port);

    private static readonly Lazy<(List<Case> Cases, double RngAfterRef, double RngAfterPort)> Cached = new(Simulate);

    private static (List<Case>, double, double) Simulate()
    {
        JsonDocument doc = GoldenData.Load("cam_bunker7_rng6060");
        JsonElement g = doc.RootElement;
        BunkerLevel level = BunkerGenerator.Generate(g.GetProperty("terrainSeed").GetInt32());
        var rng = new Rng(g.GetProperty("rngSeed").GetInt32());
        CameraSensor? cam = null;
        var cases = new List<Case>();
        foreach (JsonElement s in g.GetProperty("stills").EnumerateArray())
        {
            CameraParams p = new();
            JsonElement prm = s.GetProperty("params");
            if (prm.TryGetProperty("camRes", out var res)) p = p with { Resolution = res.GetString() == "qvga" ? CameraResolution.Qvga : CameraResolution.Qqvga };
            if (prm.TryGetProperty("camGX", out var gx)) p = p with { TilesX = gx.GetInt32() };
            // one sensor whose settings change between stills, as in the reference (the exposure state stays)
            if (cam is null) cam = new CameraSensor(p, new TofParams(), level.Terrain, rng);
            else cam.Params = p;
            var pose = new TofPose(s.GetProperty("p").Vec3(), s.GetProperty("q").Quat(), s.GetProperty("v").Vec3(), s.GetProperty("w").Vec3());
            double z0 = level.Terrain.Height(level.Spawn.X, level.Spawn.Y) + 0.12;
            CameraStill still = cam.Capture(1, pose, s.GetProperty("phase").GetString() == "FLIGHT", pose.Position.Z - (z0 - 0.1));
            cases.Add(new Case(s, still));
        }
        return (cases, g.GetProperty("rngAfter").GetDouble(), rng.NextDouble());
    }

    public static IEnumerable<object[]> Names() =>
        new[] { "standing_first", "standing_settled", "apex_looking_down", "spinning", "qvga_grid10" }.Select(n => new object[] { n });

    private static Case Get(string name) => Cached.Value.Cases.Single(c => c.Ref.GetProperty("name").GetString() == name);

    /// <summary>Pictures, thumbnails and tile labels must be identical. Continuous values may differ in the last
    /// bits: the surface texture hash takes sin of arguments up to ~5e5, where .NET and V8 round differently in about
    /// 2 % of cases (measured 2026-12-06), which moves the exposure by ~1e-15 (docs/ARCHITECTURE.md).</summary>
    private static void Near(double expected, double actual) =>
        Assert.True(Math.Abs(expected - actual) <= 1e-12 * Math.Max(1e-3, Math.Abs(expected)), $"expected {expected:R}, got {actual:R}");

    [Fact]
    public void Same_number_of_random_draws()
    {
        var (_, refAfter, portAfter) = Cached.Value;
        Assert.Equal(refAfter, portAfter);
    }

    [Theory]
    [MemberData(nameof(Names))]
    public void Picture_and_thumbnail_match(string name)
    {
        Case c = Get(name);
        byte[] full = Convert.FromBase64String(c.Ref.GetProperty("full").GetString()!);
        byte[] thumb = Convert.FromBase64String(c.Ref.GetProperty("thumb").GetString()!);
        Assert.Equal(c.Ref.GetProperty("W").GetInt32(), c.Port.Width);
        Assert.Equal(c.Ref.GetProperty("H").GetInt32(), c.Port.Height);
        int diff = 0, worst = 0;
        for (int i = 0; i < full.Length; i++)
            if (full[i] != c.Port.Image[i]) { diff++; worst = Math.Max(worst, Math.Abs(full[i] - c.Port.Image[i])); }
        _out.WriteLine($"{name}: {diff} of {full.Length} pixel values differ, worst {worst}");
        Assert.Equal(0, diff);
        Assert.Equal(thumb, c.Port.Thumb);
    }

    [Theory]
    [MemberData(nameof(Names))]
    public void Exposure_timing_and_tiles_match(string name)
    {
        Case c = Get(name);
        JsonElement r = c.Ref;
        CameraStill s = c.Port;
        Near(r.Num("gain"), s.Gain);
        Near(r.Num("te"), s.Exposure);
        Near(r.Num("ga"), s.AnalogGain);
        Assert.Equal(r.GetProperty("led").GetInt32() == 1, s.Led);
        Near(r.Num("blurPx"), s.BlurPx);
        Assert.Equal(r.GetProperty("bytes").GetInt32(), s.Bytes);
        JsonElement t = r.GetProperty("timing");
        Near(t.Num("tGrab"), s.Timing.Grab);
        Assert.Equal(t.Num("tFeat"), s.Timing.Features);
        Assert.Equal(t.Num("tJpeg"), s.Timing.Jpeg);
        Near(t.Num("tTot"), s.Timing.Total);
        Assert.Equal(t.GetProperty("px").GetInt32(), s.PixelsUsed);
        Near(t.Num("skewPx"), s.SkewPx);
        Assert.Equal(t.GetProperty("where").GetString() == "apex", s.AtApex);
        Near(t.Num("h"), s.HeightAboveFoot);
        Assert.Equal(r.GetProperty("GX").GetInt32(), s.TilesX);
        Assert.Equal(r.GetProperty("GY").GetInt32(), s.TilesY);
        Assert.Equal(r.GetProperty("labels").EnumerateArray().Select(x => (sbyte)x.GetInt32()).ToArray(), s.Labels);
        double[] conf = r.GetProperty("conf").Doubles();
        Assert.Equal(conf.Length, s.Confidence.Length);
        for (int i = 0; i < conf.Length; i++) Assert.InRange(Math.Abs(conf[i] - s.Confidence[i]), 0, 1e-6); // float32
        JsonElement[] feat = r.GetProperty("feat").EnumerateArray().ToArray();
        Assert.Equal(feat.Length, s.Tiles.Length);
        for (int i = 0; i < feat.Length; i++)
        {
            Assert.Equal(feat[i].GetProperty("k").GetInt32(), s.Tiles[i].Index);
            Near(feat[i].Num("green"), s.Tiles[i].Green);
            Near(feat[i].Num("tex"), s.Tiles[i].Texture);
            Near(feat[i].Num("coh"), s.Tiles[i].Coherence);
            Near(feat[i].Num("ml"), s.Tiles[i].Brightness);
        }
    }
}
