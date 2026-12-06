using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Game.Debug;

/// <summary>
/// Picks which points of a big cloud to draw: all of them under the budget; over it, everything within
/// <see cref="NearRange"/> m of the unit and every n-th point farther out, n growing with distance (n = 1 +
/// k·(d − near)/near, k found by bisection so the count fits the budget). Drawing only: the maps keep every point.
/// </summary>
public static class CloudThinning
{
    /// <summary>Kept whole around the unit [m].</summary>
    public const double NearRange = 3.0;

    /// <param name="budget">Most points to keep (0 = all; the near ones are always kept).</param>
    public static IEnumerable<int> Select(int n, Func<int, Vec3> at, Vec3 centre, int budget)
    {
        if (budget <= 0 || n <= budget)
        {
            for (int s = 0; s < n; s++) yield return s;
            yield break;
        }
        var d = new float[n];
        for (int s = 0; s < n; s++)
        {
            Vec3 p = at(s);
            d[s] = (float)MathUtil.Hypot(p.X - centre.X, p.Y - centre.Y);
        }
        double lo = 0, hi = 64;
        for (int it = 0; it < 14; it++)
        {
            double mid = (lo + hi) / 2;
            if (Kept(d, mid) > budget) lo = mid; else hi = mid;
        }
        for (int s = 0; s < n; s++)
            if (Keep(s, d[s], hi)) yield return s;
    }

    private static bool Keep(int s, float dist, double k)
    {
        if (dist <= NearRange) return true;
        int stride = 1 + (int)(k * (dist - NearRange) / NearRange);
        return s % stride == 0;
    }

    private static int Kept(float[] d, double k)
    {
        int m = 0;
        for (int s = 0; s < d.Length; s++) if (Keep(s, d[s], k)) m++;
        return m;
    }
}
