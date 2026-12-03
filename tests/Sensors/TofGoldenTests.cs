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
/// The dToF sensor against the JS reference run in isolation with its own rng (golden file tof_bunker7_rng5150,
/// tools/golden/export.js section 8): six frames from scripted poses, still, tilted, spinning and moving.
/// </summary>
public class TofGoldenTests
{
    private readonly ITestOutputHelper _out;
    public TofGoldenTests(ITestOutputHelper output) => _out = output;

    internal sealed record Case(JsonElement Ref, TofFrame Port, TofParams Params);

    private static readonly Lazy<(List<Case> Cases, double RngAfterRef, double RngAfterPort)> Cached = new(Simulate);

    private static (List<Case>, double, double) Simulate()
    {
        JsonDocument doc = GoldenData.Load("tof_bunker7_rng5150"); // kept alive by the cached JsonElements
        JsonElement g = doc.RootElement;
        BunkerLevel level = BunkerGenerator.Generate(g.GetProperty("terrainSeed").GetInt32());
        var rng = new Rng(g.GetProperty("rngSeed").GetInt32());
        var cases = new List<Case>();
        foreach (JsonElement f in g.GetProperty("frames").EnumerateArray())
        {
            TofParams p = new();
            JsonElement prm = f.GetProperty("params");
            if (prm.TryGetProperty("tofModel", out var model)) p = p with { Model = Enum.Parse<TofModel>(model.GetString()!) };
            if (prm.TryGetProperty("tofMode", out var mode)) p = p with { Mode = mode.GetString() == "cont" ? TofRangingMode.Continuous : TofRangingMode.Autonomous };
            if (prm.TryGetProperty("tofAmbientRange", out var amb)) p = p with { AmbientRange = amb.GetDouble() };
            var sensor = new TofSensor(p, level.Terrain, rng);
            var pose = new TofPose(f.GetProperty("p").Vec3(), f.GetProperty("q").Quat(), f.GetProperty("v").Vec3(), f.GetProperty("w").Vec3());
            TofFrame frame = sensor.Capture(0, pose, pose.Position, pose.Attitude, pose.AngularVelocity.Length);
            cases.Add(new Case(f, frame, p));
        }
        return (cases, g.GetProperty("rngAfter").GetDouble(), rng.NextDouble());
    }

    public static IEnumerable<object[]> Names() =>
        new[] { "still_north", "still_east_tilted", "apex_looking_down", "spinning_moving", "l8_continuous", "short_ambient" }.Select(n => new object[] { n });

    private static Case Get(string name) => Cached.Value.Cases.Single(c => c.Ref.GetProperty("name").GetString() == name);

    [Fact]
    public void Optics_and_power_match_the_reference()
    {
        foreach (Case c in Cached.Value.Cases)
        {
            JsonElement o = c.Ref.GetProperty("opt");
            TofOptics opt = TofOptics.From(c.Params);
            Assert.Equal(o.Num("per"), opt.Period);
            Assert.Equal(o.Num("ti"), opt.IntegrationTime);
            Assert.Equal(o.Num("range"), opt.Range, 15);
            Assert.Equal(o.Num("noiseK"), opt.NoiseK);
            Assert.Equal(o.Num("duty"), opt.Duty);
            Assert.Equal(c.Ref.Num("power"), TofOptics.Power(c.Params));
        }
    }

    [Fact]
    public void Same_number_of_random_draws()
    {
        var (_, refAfter, portAfter) = Cached.Value;
        Assert.Equal(refAfter, portAfter);
    }

    /// <summary>docs/ARCHITECTURE.md: ToF frame within 1e-9 m. The values are float32, as on the wire, so in practice
    /// this means bit-exact (measured 2026-12-03: every value of all six frames).</summary>
    [Theory]
    [MemberData(nameof(Names))]
    public void Frame_matches_the_reference(string name)
    {
        Case c = Get(name);
        JsonElement f = c.Ref;
        TofFrame p = c.Port;
        Assert.Equal(f.GetProperty("valid").EnumerateArray().Select(e => (byte)e.GetInt32()), p.Valid);
        Assert.Equal(f.GetProperty("nT").EnumerateArray().Select(e => (byte)e.GetInt32()), p.TargetCount);
        Assert.Equal(f.GetProperty("mats").EnumerateArray().Select(e => (sbyte)e.GetInt32()), p.TrueMaterials);
        Assert.Equal(f.GetProperty("tVeg").EnumerateArray().Select(e => (byte)e.GetInt32()), p.TrueVegetation);
        Assert.Equal(f.GetProperty("dropDark").GetInt32(), p.DroppedDark);
        Assert.Equal(f.GetProperty("nValid").GetInt32(), p.ValidCount);
        AssertFloats("ranges", f, p.Ranges);
        AssertFloats("hits", f, p.TrueHits);
        AssertFloats("tD", f, p.TargetDistance);
        AssertFloats("tSig", f, p.TargetSigma);
        AssertFloats("tSnr", f, p.TargetSignal);
        AssertFloats("tRefl", f, p.TargetReflectance);
        Assert.True((f.GetProperty("origin").Vec3() - p.TrueOrigin).Length < 1e-15, "origin");
        Assert.Equal(f.Num("min"), p.MinRange);
        Assert.Equal(f.Num("max"), p.MaxRange);
    }

    private void AssertFloats(string field, JsonElement f, float[] port)
    {
        double[] r = f.GetProperty(field).EnumerateArray().Select(e => e.GetDouble()).ToArray();
        Assert.Equal(r.Length, port.Length);
        int exact = 0;
        for (int i = 0; i < r.Length; i++)
        {
            float rf = (float)r[i];
            if (rf == port[i]) { exact++; continue; }
            Assert.True(Math.Abs(rf - (double)port[i]) <= 1e-9, $"{field}[{i}]: {r[i]:R} vs {port[i]:R}");
        }
        _out.WriteLine($"{field}: {exact}/{r.Length} exact");
    }

    /// <summary>The frame of the full reference sim (seed 7, after 2 s). Its rng is shared with the robot and the link,
    /// so the noise cannot match; the geometry must: which zones range, what they hit and where (within 1 mm; the
    /// golden file holds no velocities, so motion blur of the standing robot is left out).</summary>
    [Fact]
    public void Full_sim_frame_geometry_matches()
    {
        using JsonDocument doc = GoldenData.Load("tof_bunker_seed7");
        JsonElement g = doc.RootElement, f = g.GetProperty("frame");
        BunkerLevel level = BunkerGenerator.Generate(7);
        JsonElement pose = g.GetProperty("pose");
        var truth = new TofPose(pose.GetProperty("p").Vec3(), pose.GetProperty("q").Quat(), Vec3.Zero, Vec3.Zero);
        TofFrame p = new TofSensor(new TofParams(), level.Terrain, new Rng(1)).Capture(2, truth, truth.Position, truth.Attitude, 0);
        int[] mats = f.GetProperty("mats").EnumerateArray().Select(e => e.GetInt32()).ToArray();
        double[] hits = f.GetProperty("hits").EnumerateArray().Select(e => e.GetDouble()).ToArray();
        Assert.Equal(f.GetProperty("valid").EnumerateArray().Select(e => (byte)e.GetInt32()), p.Valid);
        Assert.Equal(mats.Select(m => (sbyte)m), p.TrueMaterials);
        double worst = 0;
        for (int i = 0; i < hits.Length; i++) worst = Math.Max(worst, Math.Abs(hits[i] - p.TrueHits[i]));
        _out.WriteLine($"full-sim frame: {p.ValidCount} valid zones, hits differ by at most {worst:E2} m");
        Assert.True(worst < 1e-3, $"hits differ by {worst} m");
    }
}
