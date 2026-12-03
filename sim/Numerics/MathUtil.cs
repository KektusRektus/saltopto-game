using System;

namespace Saltopto.Sim.Numerics;

/// <summary>Scalar helpers that must behave exactly like their counterparts in reference/core.js.</summary>
public static class MathUtil
{
    /// <summary>Degrees to radians factor. Reference: <c>DEG</c>.</summary>
    public const double Deg = Math.PI / 180;

    /// <summary>Reference: <c>clamp(x, a, b)</c>. NaN passes through, as in JS.</summary>
    public static double Clamp(double x, double lo, double hi) => x < lo ? lo : x > hi ? hi : x;

    /// <summary>
    /// JS <c>Math.round</c>: nearest integer, ties towards +infinity (V8: ceil, then step back if that overshoots by more
    /// than 0.5). Not <c>Math.Round</c>, which rounds ties to even.
    /// </summary>
    public static double JsRound(double x)
    {
        double c = Math.Ceiling(x);
        return c - 0.5 > x ? c - 1 : c;
    }

    /// <summary>JS <c>Math.sign(x)</c>: -1, 1, or x itself for 0, -0 and NaN (System.Math.Sign throws on NaN).</summary>
    public static double JsSign(double x) => x > 0 ? 1 : x < 0 ? -1 : x;

    /// <summary>JS <c>Math.sign(x) || 1</c>: the sign, with 0 and NaN mapped to 1.</summary>
    public static double SignOrOne(double x) => x > 0 ? 1 : x < 0 ? -1 : 1;

    /// <summary>JS <c>len || 1</c>: zero and NaN are falsy in JS, so both become 1.</summary>
    internal static double OrOne(double length) => length == 0 || double.IsNaN(length) ? 1 : length;

    public static double Hypot(double a, double b)
    {
        Span<double> v = stackalloc double[] { a, b };
        return Hypot(v);
    }

    public static double Hypot(double a, double b, double c)
    {
        Span<double> v = stackalloc double[] { a, b, c };
        return Hypot(v);
    }

    public static double Hypot(double a, double b, double c, double d)
    {
        Span<double> v = stackalloc double[] { a, b, c, d };
        return Hypot(v);
    }

    /// <summary>
    /// Port of V8's <c>Math.hypot</c> (src/builtins/math.tq): scale by the largest magnitude, Kahan-sum the squares.
    /// It is not the same as <c>Math.Sqrt(x*x + y*y)</c> in the last bit, and the reference uses it for every length.
    /// </summary>
    public static double Hypot(Span<double> values)
    {
        if (values.Length == 0) return 0;
        bool anyNaN = false;
        double max = 0;
        for (int i = 0; i < values.Length; i++)
        {
            double x = values[i];
            if (double.IsNaN(x))
            {
                anyNaN = true;
                values[i] = 0;
            }
            else
            {
                double ax = Math.Abs(x);
                values[i] = ax;
                if (ax > max) max = ax;
            }
        }
        if (max == double.PositiveInfinity) return double.PositiveInfinity;
        if (anyNaN) return double.NaN;
        if (max == 0) return 0;

        double sum = 0, compensation = 0;
        for (int i = 0; i < values.Length; i++)
        {
            double n = values[i] / max;
            double summand = n * n - compensation;
            double preliminary = sum + summand;
            compensation = (preliminary - sum) - summand;
            sum = preliminary;
        }
        return Math.Sqrt(sum) * max;
    }
}
