using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Tests.Golden;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Mapping;

/// <summary>
/// The base station's receive flow (correction, batches, registration, per-frame height, keyframes, loop closure
/// with map rebuild) against the JS reference: the frames of the map scenario, with a correction the robot applied
/// from frame 120 on (golden file map_bunker7_matcher, tools/golden/export.js section 11).
/// </summary>
public class BaseStationGoldenTests
{
    private readonly ITestOutputHelper _out;
    public BaseStationGoldenTests(ITestOutputHelper output) => _out = output;

    /// <summary>The scenario's frames; from <paramref name="corrFrom"/> on the robot has applied correction a.</summary>
    internal static List<TofPacket> Frames(int corrFrom, MapCorrection a)
    {
        double c = Math.Cos(a.Theta), s = Math.Sin(a.Theta);
        return MapFrames.All.Select((f, i) =>
        {
            TofPacket p = f.Packet;
            if (i < corrFrom) return p;
            Vec3 e = p.EstimatedPosition;
            return new TofPacket
            {
                Time = p.Time, Sequence = p.Sequence, Zones = p.Zones, FieldOfView = p.FieldOfView, Depression = p.Depression,
                MountPosition = p.MountPosition, Ranges = p.Ranges, Valid = p.Valid, TargetCount = p.TargetCount,
                TargetDistance = p.TargetDistance, TargetSigma = p.TargetSigma, TargetSignal = p.TargetSignal, TargetReflectance = p.TargetReflectance,
                EstimatedPosition = new Vec3(c * e.X - s * e.Y + a.Translation.X, s * e.X + c * e.Y + a.Translation.Y, e.Z + a.Translation.Z),
                EstimatedAttitude = Quat.FromAxisAngle(Vec3.UnitZ, a.Theta) * p.EstimatedAttitude,
                GyroRate = p.GyroRate, ResetCount = p.ResetCount, AppliedCorrection = a,
            };
        }).ToList();
    }

    [Theory]
    [InlineData("r5", 0.05)]
    [InlineData("r2", 0.02)]
    public void Receive_flow_matches_the_reference(string key, double res)
    {
        using var doc = GoldenData.Load("map_bunker7_matcher");
        JsonElement root = doc.RootElement, g = root.GetProperty(key);
        JsonElement ca = root.GetProperty("corr");
        var a = new MapCorrection(ca.GetProperty("t").Vec3(), ca.Num("th"));
        List<TofPacket> frames = Frames(root.GetProperty("corrFrom").GetInt32(), a);

        var bs = new BaseStation(new BaseStationParams { MapResolution = res }, MapBounds.Bunker);
        var bad = new List<string>();
        void Check(string what, bool ok)
        {
            if (!ok && bad.Count < 40) bad.Add(what);
        }
        static bool Near(double x, double y, double tol) => Math.Abs(x - y) <= tol;

        var batches = g.GetProperty("batches").EnumerateArray().ToList();
        int bi = 0;
        Matcher m = bs.Matcher;
        for (int i = 0; i < frames.Count; i++)
        {
            int nb = m.Log.Count, loops = m.Loops;
            bs.Receive(frames[i], frames[i].Time);
            if (m.Log.Count == nb && m.Loops == loops) continue;
            if (bi >= batches.Count) { Check($"frame {i}: extra batch", false); continue; }
            JsonElement b = batches[bi++];
            string at = $"batch at frame {i}";
            Check($"{at}: frame {b.GetProperty("i").GetInt32()} in the reference", b.GetProperty("i").GetInt32() == i);
            Check($"{at}: correction {b.GetProperty("t").Vec3()} {b.Num("th")} vs {m.T} {m.Theta}",
                (b.GetProperty("t").Vec3() - m.T).Length < 1e-9 && Near(b.Num("th"), m.Theta, 1e-11));
            Check($"{at}: ok {b.GetProperty("ok").GetBoolean()} vs {m.Last?.Ok}", b.GetProperty("ok").GetBoolean() == (m.Last?.Ok ?? false));
            Check($"{at}: used {b.GetProperty("used")} vs {m.Last?.Used}", b.GetProperty("used").ValueKind != JsonValueKind.Number || b.GetProperty("used").GetInt32() == m.Last?.Used);
            Check($"{at}: path {b.Num("path")} vs {m.Path}", Near(b.Num("path"), m.Path, 1e-9));
            Check($"{at}: keys / loops / tries", b.GetProperty("keys").GetInt32() == m.Keys.Count && b.GetProperty("loops").GetInt32() == m.Loops
                                               && b.GetProperty("loopTries").GetInt32() == m.LoopTries);
            double[] dz = b.GetProperty("dz").Doubles();
            var mdz = m.Log.Skip(nb).Select(e => e.Dz).ToArray();
            Check($"{at}: frame heights", dz.Length == mdz.Length && dz.Zip(mdz).All(p => Near(p.First, p.Second, 1e-9)));
        }
        Check($"batches {batches.Count} vs {bi}", batches.Count == bi);

        Mapper map = bs.Map;
        Check($"cells {g.GetProperty("n").GetInt32()} vs {map.Count}", g.GetProperty("n").GetInt32() == map.Count);
        Check($"triangles {g.GetProperty("tris").GetInt32()} vs {map.TriangleCount}", g.GetProperty("tris").GetInt32() == map.TriangleCount);
        Check($"hits {g.GetProperty("hits").GetInt64()} vs {map.Hits}", g.GetProperty("hits").GetInt64() == map.Hits);
        Check($"version {g.GetProperty("version").GetInt64()} vs {map.Version}", g.GetProperty("version").GetInt64() == map.Version);
        Check($"nav cells {g.GetProperty("navN").GetInt32()} vs {bs.Nav.Count}", g.GetProperty("navN").GetInt32() == bs.Nav.Count);
        int mesh = map.Chunks.Sum(c => map.MeshChunk(c).Triangles);
        Check($"mesh {g.GetProperty("mesh").GetInt32()} vs {mesh}", g.GetProperty("mesh").GetInt32() == mesh);
        PointCloud pc = map.BuildPointCloud();
        Check($"cloud {g.GetProperty("cloud").GetInt32()} vs {pc.Count}", g.GetProperty("cloud").GetInt32() == pc.Count);
        double[] first = g.GetProperty("cloudFirst").Doubles();
        for (int i = 0; i < Math.Min(first.Length, pc.Positions.Length); i++)
            Check($"cloud value {i}: {first[i]} vs {pc.Positions[i]}", Math.Abs(first[i] - pc.Positions[i]) <= 1e-5);

        _out.WriteLine($"{key}: {bi} batches, {m.Accepted} accepted, {m.Loops} loops ({m.LoopTries} tries), correction {m.T} {m.Theta / MathUtil.Deg:F3} deg");
        Assert.True(m.Loops >= 1, "the scenario must close a loop");
        Assert.True(bad.Count == 0, string.Join(Environment.NewLine, bad));
    }
}
