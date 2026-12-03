using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Text.Json;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Levels;
using Saltopto.Tests.Golden;
using Xunit;

namespace Saltopto.Tests.Levels;

/// <summary>
/// The C# bunker generator against the JS reference: primitives (level_bunker_*), layout, heightfield and terrain
/// queries (terrain_bunker_*). Tolerances: see docs/ARCHITECTURE.md and docs/DECISIONS.md (libm).
/// </summary>
public class BunkerGoldenTests
{
    public static readonly TheoryData<int> Seeds = new() { 1, 7, 42 };

    /// <summary>
    /// Values derived from sin/cos (box rotations) may differ from V8 by a few ulp; everything else must be exact.
    /// Measured 2026-12-03: only tilted slabs differ, by at most 1.4e-17 to 1.1e-16.
    /// </summary>
    private const double LibmAbs = 1e-15;

    /// <summary>
    /// Query results (ray distances, normals, topAt) that hit those rotated boxes. Measured: at most 1.8e-15 m.
    /// All other queries are bit-exact.
    /// </summary>
    private const double QueryAbs = 1e-14;

    private sealed class Check
    {
        private readonly List<string> _errors = new();

        public void Eq(string what, double expected, double actual, double tol = 0)
        {
            if (expected == actual || Math.Abs(expected - actual) <= tol) return;
            _errors.Add($"{what}: expected {expected:R}, got {actual:R} (diff {expected - actual:E2}, {Ulp.Distance(expected, actual)} ulp)");
        }

        public void Eq(string what, Vec3 expected, Vec3 actual, double tol = 0)
        {
            Eq(what + ".x", expected.X, actual.X, tol);
            Eq(what + ".y", expected.Y, actual.Y, tol);
            Eq(what + ".z", expected.Z, actual.Z, tol);
        }

        public void True(string what, bool ok)
        {
            if (!ok) _errors.Add(what);
        }

        public void AssertNone() =>
            Assert.True(_errors.Count == 0, $"{_errors.Count} mismatches:\n" + string.Join("\n", _errors.Take(40)));
    }

    private static readonly Dictionary<int, BunkerLevel> Levels = new();

    private static BunkerLevel Level(int seed)
    {
        lock (Levels)
        {
            if (!Levels.TryGetValue(seed, out var level)) Levels[seed] = level = BunkerGenerator.Generate(seed);
            return level;
        }
    }

    private static string TypeName(PrimType t) => t switch
    {
        PrimType.Box => "box",
        PrimType.Cylinder => "cyl",
        PrimType.Ring => "ring",
        _ => "leaf",
    };

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Prims_match_reference(int seed)
    {
        using var doc = GoldenData.Load("level_bunker_" + seed);
        var expected = doc.RootElement.GetProperty("prims").EnumerateArray().ToList();
        var prims = Level(seed).Terrain.Prims;
        Assert.Equal(expected.Count, prims.Count);
        Assert.Equal(doc.RootElement.Num("size"), Level(seed).Terrain.Size);

        var c = new Check();
        for (int i = 0; i < prims.Count; i++)
        {
            JsonElement e = expected[i];
            Prim p = prims[i];
            string at = $"prim {i} ({p.Kind})";
            c.True($"{at} type: expected {e.GetProperty("type").GetString()}, got {TypeName(p.Type)}", e.GetProperty("type").GetString() == TypeName(p.Type));
            c.True($"{at} kind: expected {e.GetProperty("kind").GetString()}", e.GetProperty("kind").GetString() == p.Kind);
            c.True($"{at} mat: expected {e.GetProperty("mat").GetInt32()}, got {p.Material}", e.GetProperty("mat").GetInt32() == p.Material);
            c.Eq(at + " c", e.GetProperty("c").Vec3(), p.Center);
            if (p.Type == PrimType.Box)
            {
                c.Eq(at + " e", e.GetProperty("e").Vec3(), p.HalfExtents);
                double[] r = e.GetProperty("R").Doubles();
                for (int k = 0; k < 9; k++) c.Eq($"{at} R[{k}]", r[k], p.Rotation[k], LibmAbs);
            }
            else
            {
                c.Eq(at + " a", e.GetProperty("a").Vec3(), p.Axis);
                c.Eq(at + " r", e.Num("r"), p.Radius);
                c.Eq(at + " hl", e.Num("hl"), p.HalfLength);
            }
        }
        c.AssertNone();
    }

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Layout_matches_reference(int seed)
    {
        using var doc = GoldenData.Load("terrain_bunker_" + seed);
        JsonElement g = doc.RootElement;
        BunkerLevel level = Level(seed);

        Assert.Equal(g.GetProperty("N").GetInt32(), level.Terrain.N);
        Assert.Equal(g.GetProperty("openN").GetInt32(), level.OpenN);
        Assert.Equal(g.Num("openG"), level.OpenCell);
        var open = new StringBuilder(level.Open.Length);
        foreach (bool b in level.Open) open.Append(b ? '1' : '0');
        Assert.Equal(g.GetProperty("open").GetString(), open.ToString());

        var c = new Check();
        var rooms = g.GetProperty("rooms").EnumerateArray().ToList();
        Assert.Equal(rooms.Count, level.Rooms.Count);
        for (int i = 0; i < rooms.Count; i++)
        {
            JsonElement e = rooms[i];
            Room r = level.Rooms[i];
            c.True($"room {i} grid", e.GetProperty("i").GetInt32() == r.I && e.GetProperty("j").GetInt32() == r.J);
            c.True($"room {i} big", e.GetProperty("big").GetBoolean() == r.Big);
            c.Eq($"room {i} cx", e.Num("cx"), r.Center.X);
            c.Eq($"room {i} cy", e.Num("cy"), r.Center.Y);
            c.Eq($"room {i} w", e.Num("w"), r.Width);
            c.Eq($"room {i} h", e.Num("h"), r.Depth);
        }
        c.True("startRoom", g.GetProperty("startRoom").GetInt32() == level.StartRoom);
        double[] spawn = g.GetProperty("spawn").Doubles(), baseXy = g.GetProperty("base").Doubles();
        c.Eq("spawn.x", spawn[0], level.Spawn.X);
        c.Eq("spawn.y", spawn[1], level.Spawn.Y);
        c.Eq("base.x", baseXy[0], level.Base.X);
        c.Eq("base.y", baseXy[1], level.Base.Y);

        var puddles = g.GetProperty("puddles").EnumerateArray().ToList();
        Assert.Equal(puddles.Count, level.Puddles.Count);
        for (int i = 0; i < puddles.Count; i++)
        {
            c.Eq($"puddle {i} c", puddles[i].GetProperty("c").Vec3(), level.Puddles[i].Center);
            c.Eq($"puddle {i} rx", puddles[i].Num("rx"), level.Puddles[i].RadiusX);
            c.Eq($"puddle {i} ry", puddles[i].Num("ry"), level.Puddles[i].RadiusY);
        }
        var labels = g.GetProperty("labels").EnumerateArray().ToList();
        Assert.Equal(labels.Count, level.Labels.Count);
        for (int i = 0; i < labels.Count; i++)
        {
            c.True($"label {i} text", labels[i].GetProperty("text").GetString() == level.Labels[i].Text);
            c.Eq($"label {i} pos", labels[i].GetProperty("pos").Vec3(), level.Labels[i].Position);
        }
        c.AssertNone();
    }

    private static uint Fnv1a(ReadOnlySpan<byte> bytes)
    {
        uint h = 0x811c9dc5;
        foreach (byte b in bytes) h = unchecked((h ^ b) * 0x01000193);
        return h;
    }

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Heightfield_matches_reference_bit_for_bit(int seed)
    {
        using var doc = GoldenData.Load("terrain_bunker_" + seed);
        JsonElement g = doc.RootElement;
        Terrain ter = Level(seed).Terrain;

        // Samples first: they say where it went wrong if the hashes differ.
        double[] hSample = g.GetProperty("hSample").Doubles();
        double[] mSample = g.GetProperty("mSample").Doubles();
        var c = new Check();
        for (int s = 0; s < hSample.Length; s++)
        {
            c.Eq($"h[{s * 997}]", hSample[s], ter.Heights[s * 997]);
            c.Eq($"m[{s * 997}]", mSample[s], ter.Materials[s * 997]);
        }
        c.AssertNone();

        Assert.True(BitConverter.IsLittleEndian); // the hash is over little-endian float32 bytes, as in JS on x86/ARM
        Assert.Equal(g.GetProperty("hHash").GetUInt32(), Fnv1a(System.Runtime.InteropServices.MemoryMarshal.AsBytes(ter.Heights.AsSpan())));
        Assert.Equal(g.GetProperty("mHash").GetUInt32(), Fnv1a(ter.Materials));
    }

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Point_queries_match_reference(int seed)
    {
        using var doc = GoldenData.Load("terrain_bunker_" + seed);
        Terrain ter = Level(seed).Terrain;
        var c = new Check();
        int i = 0;
        foreach (JsonElement e in doc.RootElement.GetProperty("points").EnumerateArray())
        {
            Vec3 p = e.GetProperty("p").Vec3();
            string at = $"point {i++} {p}";
            c.Eq(at + " height", e.Num("height"), ter.Height(p.X, p.Y));
            c.Eq(at + " normal", e.GetProperty("normal").Vec3(), ter.Normal(p.X, p.Y));
            c.True(at + " mat", e.GetProperty("mat").GetInt32() == ter.MaterialAt(p.X, p.Y));
            c.True(at + " solid", e.GetProperty("solid").GetBoolean() == ter.SolidAt(p));
            Contact? contact = ter.Contact(p);
            JsonElement ec = e.GetProperty("contact");
            if (ec.ValueKind == JsonValueKind.Null || contact is null)
            {
                c.True($"{at} contact: expected {(ec.ValueKind == JsonValueKind.Null ? "none" : "one")}, got {(contact is null ? "none" : "one")}",
                    (ec.ValueKind == JsonValueKind.Null) == (contact is null));
            }
            else
            {
                c.Eq(at + " contact.pen", ec.Num("pen"), contact.Value.Depth, QueryAbs);
                c.Eq(at + " contact.n", ec.GetProperty("n").Vec3(), contact.Value.Normal, QueryAbs);
            }
            c.Eq(at + " top", e.Num("top"), ter.TopAt(p.X, p.Y), QueryAbs);
        }
        c.AssertNone();
    }

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Rays_match_reference(int seed)
    {
        using var doc = GoldenData.Load("terrain_bunker_" + seed);
        Terrain ter = Level(seed).Terrain;
        var c = new Check();
        int i = 0;
        foreach (JsonElement e in doc.RootElement.GetProperty("rays").EnumerateArray())
        {
            Vec3 o = e.GetProperty("o").Vec3(), d = e.GetProperty("d").Vec3();
            string at = $"ray {i++}";
            RayHit? hit = ter.RayAll(o, d, 8, null);
            JsonElement eh = e.GetProperty("hit");
            if (eh.ValueKind == JsonValueKind.Null || hit is null)
            {
                c.True($"{at}: expected {(eh.ValueKind == JsonValueKind.Null ? "miss" : "hit")}", (eh.ValueKind == JsonValueKind.Null) == (hit is null));
                continue;
            }
            c.Eq(at + " t", eh.Num("t"), hit.Value.T, QueryAbs);
            c.Eq(at + " n", eh.GetProperty("n").Vec3(), hit.Value.Normal, QueryAbs);
            c.True($"{at} mat: expected {eh.GetProperty("mat").GetInt32()}, got {hit.Value.Material}", eh.GetProperty("mat").GetInt32() == hit.Value.Material);
        }
        c.AssertNone();
    }
}
