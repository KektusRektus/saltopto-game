using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Base.Mapping;
using Saltopto.Tests.Golden;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Mapping;

/// <summary>
/// The base station map against the JS reference: the first 150 frames of the golden map scenario inserted at 5 cm
/// and at 2 cm (fine mode) cells; every cell's evidence, display decision, class and confidence, the triangle,
/// mesh and point counts (golden file map_bunker7_mapper, tools/golden/export.js section 10).
/// </summary>
public class MapperGoldenTests
{
    private readonly ITestOutputHelper _out;
    public MapperGoldenTests(ITestOutputHelper output) => _out = output;

    private static Mapper Build(double res, int frames)
    {
        var m = new Mapper(MapBounds.Bunker, res);
        foreach (MapFrame f in MapFrames.All.Take(frames)) m.Insert(f.Packet, f.Position, f.Attitude);
        return m;
    }

    [Theory]
    [InlineData("r5", 0.05)]
    [InlineData("r2", 0.02)]
    public void Map_matches_the_reference(string key, double res)
    {
        using var doc = GoldenData.Load("map_bunker7_mapper");
        JsonElement g = doc.RootElement.GetProperty(key);
        Mapper m = Build(res, doc.RootElement.GetProperty("frames").GetInt32());
        Assert.Equal(g.GetProperty("fine").GetBoolean(), m.Fine);

        var bad = new List<string>();
        void Check(string what, bool ok)
        {
            if (!ok && bad.Count < 40) bad.Add(what);
        }
        static bool Near(double a, double b, double rel) => Math.Abs(a - b) <= rel * Math.Max(1, Math.Abs(a));

        Check($"cells {g.GetProperty("n").GetInt32()} vs {m.Count}", g.GetProperty("n").GetInt32() == m.Count);
        Check($"triangles {g.GetProperty("tris").GetInt32()} vs {m.TriangleCount}", g.GetProperty("tris").GetInt32() == m.TriangleCount);
        Check($"raw {g.GetProperty("nRaw").GetInt32()} vs {m.RawCount}", g.GetProperty("nRaw").GetInt32() == m.RawCount);
        Check($"hits {g.GetProperty("hits").GetInt64()} vs {m.Hits}", g.GetProperty("hits").GetInt64() == m.Hits);
        Check($"version {g.GetProperty("version").GetInt64()} vs {m.Version}", g.GetProperty("version").GetInt64() == m.Version);
        Check($"floorZ {g.Num("floorZ")} vs {m.FloorZ}", Near(g.Num("floorZ"), m.FloorZ ?? double.NaN, 1e-12));
        var dark = g.GetProperty("dark").EnumerateArray().Select(e => e[1].GetInt32()).OrderBy(x => x).ToList();
        Check("dark squares", dark.SequenceEqual(m.DarkSquares().Select(d => d.Count).OrderBy(x => x)));

        // per cell, in the reference's evaluation order (normalAt, then show, classify, confidence)
        int n = Math.Min(m.Count, g.GetProperty("n").GetInt32()), shownDiff = 0, classDiff = 0;
        JsonElement slots = g.GetProperty("slots");
        for (int s = 0; s < n; s++)
        {
            JsonElement e = slots[s];
            m.NormalAt(s);
            int nb = m.CachedFit(s)?.Neighbours ?? -1;
            bool show = m.Show(s);
            int cls = (int)m.Classify(s);
            double conf = m.Confidence(s);
            string at = $"cell {s}";
            Check($"{at} voxel {e[0].GetInt64()} vs {m.VoxelId(s)}", e[0].GetInt64() == m.VoxelId(s));
            Check($"{at} log-odds {e[1].GetDouble()} vs {m.LogOdds(s)}", Near(e[1].GetDouble(), m.LogOdds(s), 1e-6));
            var sum = m.PositionSum(s);
            Check($"{at} sum", Near(e[2].GetDouble(), sum.X, 1e-6) && Near(e[3].GetDouble(), sum.Y, 1e-6) && Near(e[4].GetDouble(), sum.Z, 1e-6));
            Check($"{at} weight {e[5].GetDouble()} vs {m.Weight(s)}", Near(e[5].GetDouble(), m.Weight(s), 1e-6));
            Check($"{at} hits/misses/multi", e[6].GetInt32() == m.HitCount(s) && e[7].GetInt32() == m.MissCount(s) && e[12].GetInt32() == m.MultiCount(s));
            Check($"{at} footprint", Near(e[8].GetDouble(), m.Footprint(s), 1e-6));
            Check($"{at} xsig/snr/refl", Near(e[9].GetDouble(), m.ExcessSigma(s), 1e-6) && Near(e[10].GetDouble(), m.Signal(s), 1e-6) && Near(e[11].GetDouble(), m.Reflectance(s), 1e-6));
            Check($"{at} last frame", e[13].GetInt32() == m.LastFrame(s));
            Check($"{at} neighbours {e[16].GetInt32()} vs {nb}", e[16].GetInt32() == nb);
            Check($"{at} confidence {e[17].GetDouble()} vs {conf}", Near(e[17].GetDouble(), conf, 1e-9));
            if ((e[14].GetInt32() == 1) != show) shownDiff++;
            if (e[15].GetInt32() != cls) classDiff++;
        }
        Check($"shown differs on {shownDiff} cells", shownDiff == 0);
        Check($"class differs on {classDiff} cells", classDiff == 0);

        int mesh = m.Chunks.Sum(c => m.MeshChunk(c).Triangles);
        Check($"mesh triangles {g.GetProperty("mesh").GetInt32()} vs {mesh}", g.GetProperty("mesh").GetInt32() == mesh);
        PointCloud pc = m.BuildPointCloud();
        Check($"cloud points {g.GetProperty("cloud").GetInt32()} vs {pc.Count}", g.GetProperty("cloud").GetInt32() == pc.Count);
        double[] first = g.GetProperty("cloudFirst").Doubles();
        for (int i = 0; i < Math.Min(first.Length, pc.Positions.Length); i++)
            Check($"cloud value {i}: {first[i]} vs {pc.Positions[i]}", Near(first[i], pc.Positions[i], 1e-6));

        _out.WriteLine($"{key}: {m.Count} cells, {m.TriangleCount} triangles, {mesh} shown, {pc.Count} points");
        Assert.True(bad.Count == 0, string.Join(Environment.NewLine, bad));
    }
}
