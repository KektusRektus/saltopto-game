using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Base.Mapping;

/// <summary>
/// Laser points at the base station: averaging cells (each cell keeps the mean of the points that fell in it), so
/// the cell size is the minimum spacing of the cloud. Reference: <c>class LaserMap</c> with 3 mm cells (the
/// foot-patch query is not ported: no footstep planning yet).
/// </summary>
public sealed class LaserMap
{
    /// <summary>The reference's cell size [m] (~11 points per cm² of a swept surface).</summary>
    public const double ReferenceResolution = 0.003;
    /// <summary>Cell size = minimum point spacing [m].</summary>
    public double Resolution { get; }

    public LaserMap(double resolution = ReferenceResolution) => Resolution = resolution;

    private readonly Dictionary<long, int> _index = new();
    private readonly List<Vec3> _sum = new();
    private readonly List<int> _count = new();

    public int Count => _sum.Count;
    /// <summary>Bumped on every change (views redraw when it moves).</summary>
    public int Version { get; private set; }

    public void Add(Vec3 p)
    {
        long i = (long)Math.Floor(p.X / Resolution) + 1_000_000, j = (long)Math.Floor(p.Y / Resolution) + 1_000_000,
            k = (long)Math.Floor((p.Z + 1) / Resolution);
        long key = (k * 2_000_000 + j) * 2_000_000 + i;
        if (!_index.TryGetValue(key, out int s))
        {
            s = _sum.Count;
            _index[key] = s;
            _sum.Add(Vec3.Zero);
            _count.Add(0);
        }
        _sum[s] += p;
        _count[s]++;
        Version++;
    }

    /// <summary>Mean position of cell <paramref name="s"/> (cells in the order they appeared).</summary>
    public Vec3 this[int s] => _sum[s] * (1.0 / _count[s]);

    /// <summary>Cells whose mean lies inside the box (<paramref name="min"/>, <paramref name="max"/>).</summary>
    public int CountIn(Vec3 min, Vec3 max)
    {
        int n = 0;
        for (int s = 0; s < _sum.Count; s++)
        {
            Vec3 p = this[s];
            if (p.X >= min.X && p.X <= max.X && p.Y >= min.Y && p.Y <= max.Y && p.Z >= min.Z && p.Z <= max.Z) n++;
        }
        return n;
    }

    public void Clear()
    {
        _index.Clear();
        _sum.Clear();
        _count.Clear();
        Version++;
    }

    /// <summary>Rows of line peaks -> 3D points (camera ray × laser plane), placed with the pose
    /// (<paramref name="p"/>, <paramref name="q"/>) and moved along each row's read-out time by the robot's own gyro and
    /// velocity. Reference: <c>laserTriangulate</c>.</summary>
    public static List<Vec3> Triangulate(LaserPacket pkt, Vec3 p, Quat q)
    {
        LaserGeometry G = pkt.Geometry;
        int W = pkt.Width, H = pkt.Height;
        double th = Math.Tan(pkt.HorizontalFov / 2), tv = th * H / W;
        var output = new List<Vec3>();
        double off = Vec3.Dot(G.L - G.C, G.N);
        for (int row = 0; row < H; row++)
        {
            double u = pkt.Rows[row];
            if (double.IsNaN(u)) continue;
            double v = (row + 0.5) / H, uu = u / W;
            Vec3 db = G.F + G.Ly * (-(2 * uu - 1) * th) + G.Up * (-(2 * v - 1) * tv);
            double den = Vec3.Dot(db, G.N);
            if (Math.Abs(den) < 1e-6) continue;
            double t = off / den;
            if (t <= 0) continue;
            Vec3 pb = G.C + db * t;
            double tb = (v - 0.5) * pkt.Readout;
            Vec3 rot = pkt.Gyro * tb;
            double ang = rot.Length;
            Quat qr = ang > 1e-9 ? q * Quat.FromAxisAngle(rot * (1 / ang), ang) : q;
            output.Add(p + pkt.EstimatedVelocity * tb + Mat3.FromQuat(qr) * pb);
        }
        return output;
    }
}
