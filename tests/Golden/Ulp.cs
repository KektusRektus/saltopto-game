using System;

namespace Saltopto.Tests.Golden;

/// <summary>Distance between two doubles in units in the last place (0 = bit-identical).</summary>
public static class Ulp
{
    public static long Distance(double a, double b)
    {
        if (a == b) return 0; // also treats +0 and -0 as equal
        if (double.IsNaN(a) || double.IsNaN(b)) return long.MaxValue;
        long ia = BitConverter.DoubleToInt64Bits(a), ib = BitConverter.DoubleToInt64Bits(b);
        if (ia < 0) ia = long.MinValue - ia;
        if (ib < 0) ib = long.MinValue - ib;
        return Math.Abs(ia - ib);
    }
}
