using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Base.Mapping;

/// <summary>
/// Finds dToF returns from things that move: a return inside space that earlier rays have passed through several
/// times (and that has rarely returned anything itself) cannot be a wall. Keeps its own coarse grid (10 cm) of
/// see-through counts and return counts, fed with every placed frame. Base station only: packets, no truth.
/// Not in the reference.
/// </summary>
public sealed class MotionDetector
{
    public const double Cell = 0.10;
    /// <summary>Rays stop this short of their return (the return's own blur) [m].</summary>
    public const double Margin = 0.15;
    public const int MinSeenThrough = 4;
    public const double FloorClear = 0.15;

    private readonly Dictionary<long, (int Free, int Hit)> _grid = new();

    private static long Key(Vec3 p) =>
        ((long)Math.Floor(p.Z / Cell) + 1000) * 4_000_000_000L + ((long)Math.Floor(p.Y / Cell) + 20_000) * 40_000L + (long)Math.Floor(p.X / Cell) + 20_000;

    /// <summary>A zone with no return saw nothing this far [m] (the dark bunker: the sensor reaches ~4 m).</summary>
    public const double EmptyRange = 2.0;

    /// <summary>One frame (every zone's ray, NaN range = no return): returns the points that look like moving
    /// things, then learns from the frame.</summary>
    /// <param name="floorZ">The map's floor: near it, rays graze the floor and nothing is judged.</param>
    public List<Vec3> Add(Vec3 origin, IReadOnlyList<(Vec3 Direction, double Range)> rays, double floorZ)
    {
        var moving = new List<Vec3>();
        foreach (var (d, r) in rays)
        {
            if (double.IsNaN(r)) continue;
            Vec3 p = origin + d * r;
            if (p.Z < floorZ + FloorClear) continue;
            if (_grid.TryGetValue(Key(p), out var c) && c.Free >= MinSeenThrough && c.Free > 3 * c.Hit) moving.Add(p);
        }
        // a lone flagged return is noise or drift; something that moves covers neighbouring zones
        moving = moving.FindAll(a => moving.Exists(b => b != a && (a - b).Length < 0.3));
        foreach (var (d, r) in rays)
        {
            double end;
            if (double.IsNaN(r)) end = EmptyRange;
            else
            {
                long k = Key(origin + d * r);
                _grid.TryGetValue(k, out var c);
                _grid[k] = (c.Free, Math.Min(c.Hit + 1, 10_000));
                end = r - Margin;
            }
            long last = long.MinValue;
            for (double t = 0.05; t < end; t += Cell * 0.7)
            {
                Vec3 s = origin + d * t;
                if (s.Z < floorZ + FloorClear) continue;
                long kk = Key(s);
                if (kk == last) continue;
                last = kk;
                _grid.TryGetValue(kk, out var f);
                _grid[kk] = (Math.Min(f.Free + 1, 10_000), f.Hit);
            }
        }
        return moving;
    }
}
