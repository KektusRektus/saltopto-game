using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim.Numerics;
using Saltopto.Tests.Golden;
using Xunit;

namespace Saltopto.Tests.Numerics;

/// <summary>
/// Compares the C# math helpers with reference/core.js on 200 reproducible random cases (golden file math_seed2024,
/// written by tools/golden/export.js section 5).
/// </summary>
public class MathGoldenTests
{
    private static readonly List<JsonElement> Cases;
    private static readonly JsonDocument Doc;

    static MathGoldenTests()
    {
        Doc = GoldenData.Load("math_seed2024");
        Cases = Doc.RootElement.GetProperty("cases").EnumerateArray().ToList();
    }

    /// <summary>Collects mismatches so one failure message lists all of them, with their ULP distance.</summary>
    private sealed class Check
    {
        private readonly List<string> _errors = new();
        private readonly long _maxUlp;
        private readonly double _maxAbs;

        /// <param name="maxUlp">Allowed distance in ulp (0 = bit-identical).</param>
        /// <param name="maxAbs">Also accept an absolute difference up to this (for compound expressions with cancellation).</param>
        public Check(long maxUlp, double maxAbs = 0)
        {
            _maxUlp = maxUlp;
            _maxAbs = maxAbs;
        }

        public void Eq(string what, int i, double expected, double actual)
        {
            long d = Ulp.Distance(expected, actual);
            if (d > _maxUlp && !(Math.Abs(expected - actual) <= _maxAbs))
                _errors.Add($"case {i} {what}: expected {expected:R}, got {actual:R} ({d} ulp, abs {Math.Abs(expected - actual):E1})");
        }

        public void Eq(string what, int i, Vec3 expected, Vec3 actual)
        {
            Eq(what + ".x", i, expected.X, actual.X);
            Eq(what + ".y", i, expected.Y, actual.Y);
            Eq(what + ".z", i, expected.Z, actual.Z);
        }

        public void Eq(string what, int i, Quat expected, Quat actual)
        {
            Eq(what + ".w", i, expected.W, actual.W);
            Eq(what + ".x", i, expected.X, actual.X);
            Eq(what + ".y", i, expected.Y, actual.Y);
            Eq(what + ".z", i, expected.Z, actual.Z);
        }

        public void Eq(string what, int i, double[] expected, Mat3 actual)
        {
            for (int k = 0; k < 9; k++) Eq($"{what}[{k}]", i, expected[k], actual[k]);
        }

        public void AssertNone()
        {
            Assert.True(_errors.Count == 0, $"{_errors.Count} mismatches:\n" + string.Join("\n", _errors.Take(40)));
        }
    }

    [Fact]
    public void Hypot_matches_V8_exactly()
    {
        var c = new Check(0);
        for (int i = 0; i < Cases.Count; i++)
        {
            var e = Cases[i];
            Vec3 a = e.GetProperty("a").Vec3();
            Quat q = e.GetProperty("q1").Quat();
            c.Eq("hypot2", i, e.Num("hypot2"), MathUtil.Hypot(a.X, a.Y));
            c.Eq("hypot3", i, e.Num("hypot3"), MathUtil.Hypot(a.X, a.Y, a.Z));
            c.Eq("hypot4", i, e.Num("hypot4"), MathUtil.Hypot(q.W, q.X, q.Y, q.Z));
            c.Eq("len", i, e.Num("hypot3"), a.Length);
        }
        int k = 0;
        foreach (var edge in Doc.RootElement.GetProperty("hypotEdge").EnumerateArray())
        {
            double[] v = edge.GetProperty("in").Doubles();
            c.Eq("hypotEdge", k++, edge.Num("out"), MathUtil.Hypot(v[0], v[1], v[2]));
        }
        c.AssertNone();
    }

    [Fact]
    public void Arithmetic_only_helpers_match_exactly()
    {
        var c = new Check(0);
        for (int i = 0; i < Cases.Count; i++)
        {
            var e = Cases[i];
            Quat q1 = e.GetProperty("q1").Quat(), q2 = e.GetProperty("q2").Quat();
            Vec3 b = e.GetProperty("b").Vec3();
            Mat3 m = Mat3.FromQuat(q1);
            c.Eq("qmul", i, e.GetProperty("qmul").Quat(), q1 * q2);
            c.Eq("qmat", i, e.GetProperty("qmat").Doubles(), m);
            c.Eq("mv", i, e.GetProperty("mv").Vec3(), m * b);
            c.Eq("mtv", i, e.GetProperty("mtv").Vec3(), m.TransposeMultiply(b));
        }
        c.AssertNone();
    }

    /// <summary>
    /// sin, cos, atan2, exp... come from the platform's libm in .NET and from V8's fdlibm port in the reference.
    /// They differ by 1-2 ulp (measured 2026-12-03 on Windows). Whether to port V8's libm for bit-exact,
    /// cross-platform results is an open question in docs/DECISIONS.md; until then these bounds document the gap.
    /// </summary>
    [Fact]
    public void Libm_functions_are_within_2_ulp()
    {
        var c = new Check(2);
        for (int i = 0; i < Cases.Count; i++)
        {
            var e = Cases[i];
            double x = e.Num("x"), y = e.Num("y");
            c.Eq("sin", i, e.Num("sin"), Math.Sin(x));
            c.Eq("cos", i, e.Num("cos"), Math.Cos(x));
            c.Eq("atan2", i, e.Num("atan2"), Math.Atan2(y, x));
            c.Eq("asin", i, e.Num("asin"), Math.Asin(x / 10));
            c.Eq("sqrt", i, e.Num("sqrt"), Math.Sqrt(Math.Abs(x)));
            c.Eq("log", i, e.Num("log"), Math.Log(e.Num("u")));
            c.Eq("exp", i, e.Num("exp"), Math.Exp(x));
        }
        c.AssertNone();
    }

    /// <summary>
    /// Helpers built on libm: a 1-ulp input difference can grow in relative terms where terms cancel
    /// (e.g. sy*sp*sr + cy*cr), so the bound here is absolute. All values are of order 1.
    /// </summary>
    [Fact]
    public void Libm_based_helpers_are_within_1e_15()
    {
        var c = new Check(2, 1e-15);
        for (int i = 0; i < Cases.Count; i++)
        {
            var e = Cases[i];
            Vec3 a = e.GetProperty("a").Vec3();
            Quat q1 = e.GetProperty("q1").Quat();
            c.Eq("qaxis", i, e.GetProperty("qaxis").Quat(), Quat.FromAxisAngle(a, e.Num("ang")));
            var eu = e.GetProperty("euler");
            var (roll, pitch, yaw) = q1.ToEuler();
            c.Eq("euler.roll", i, eu.Num("roll"), roll);
            c.Eq("euler.pitch", i, eu.Num("pitch"), pitch);
            c.Eq("euler.yaw", i, eu.Num("yaw"), yaw);
            c.Eq("yawOf", i, e.Num("yaw_of"), q1.Yaw);
            c.Eq("rotZYX", i, e.GetProperty("rotZYX").Doubles(), Mat3.FromYawPitchRoll(e.Num("yaw"), e.Num("pitch"), e.Num("roll")));
        }
        c.AssertNone();
    }
}
