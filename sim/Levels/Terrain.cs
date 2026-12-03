using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

/// <summary>
/// The level's geometry: a 2.5D heightfield (floor, rubble, puddles, grass) plus 3D primitives for everything with
/// space under or behind it (walls, crates, barrels, pipes, the Thing). Reference: <c>class Terrain</c> in core.js.
/// Generators (e.g. <see cref="BunkerGenerator"/>) fill it, then call <see cref="BuildGrid"/>.
/// </summary>
public sealed class Terrain : ITerrain
{
    /// <summary>Height of the tall-grass layer [m]. Reference: <c>GRASS_H</c>.</summary>
    public const double GrassHeight = 0.16;
    /// <summary>Leaf density in tall grass [1/m]. Reference: <c>GRASS_DENS</c>.</summary>
    public const double GrassDensity = 9;

    private static readonly List<int> NoPrims = new();

    /// <summary>Side length of the square level [m].</summary>
    public double Size { get; }
    /// <summary>Heightfield grid spacing [m].</summary>
    public double Resolution { get; }
    /// <summary>Heightfield nodes per side.</summary>
    public int N { get; }
    /// <summary>World coordinate of heightfield node 0 on both axes [m] (the level is centred on 0).</summary>
    public double Origin { get; }

    /// <summary>Heightfield [m], row-major (index = iy * N + ix). float, like the reference's Float32Array.</summary>
    public float[] Heights { get; }
    /// <summary>Material index per heightfield node.</summary>
    public byte[] Materials { get; }

    private readonly List<Prim> _prims = new();
    public IReadOnlyList<Prim> Prims => _prims;

    // Broadphase: 1 m cells listing the prims whose bounds overlap them.
    private int _gridN;
    private List<int>[] _cells = Array.Empty<List<int>>();
    private int[] _stamp = Array.Empty<int>();
    private int _stampId;

    public Terrain(double size, double resolution)
    {
        Size = size;
        Resolution = resolution;
        N = (int)MathUtil.JsRound(size / resolution) + 1;
        Origin = -size / 2;
        Heights = new float[N * N];
        Materials = new byte[N * N];
    }

    public int Index(int ix, int iy) => iy * N + ix;

    // ---- primitive constructors (reference: box, aabb, cyl, ring, leaf) --------------------------------------------

    /// <summary>Box centred at <paramref name="center"/> with full <paramref name="size"/>, rotated by yaw (z), pitch (y), roll (x) [rad].</summary>
    public int AddBox(Vec3 center, Vec3 size, int material, string kind, double yaw = 0, double pitch = 0, double roll = 0) =>
        Add(new Prim
        {
            Type = PrimType.Box, Center = center, HalfExtents = new(size.X / 2, size.Y / 2, size.Z / 2),
            Rotation = Mat3.FromYawPitchRoll(yaw, pitch, roll), Material = material, Kind = kind,
        });

    /// <summary>Axis-aligned box from its min and max corners.</summary>
    public int AddAabb(double x0, double y0, double z0, double x1, double y1, double z1, int material, string kind) =>
        AddBox(new((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new(x1 - x0, y1 - y0, z1 - z0), material, kind);

    public int AddCylinder(Vec3 center, Vec3 axis, double radius, double length, int material, string kind) =>
        Add(new Prim
        {
            Type = PrimType.Cylinder, Center = center, Axis = axis.Normalized(), Radius = radius, HalfLength = length / 2,
            Material = material, Kind = kind,
        });

    public int AddRing(Vec3 center, Vec3 axis, double outerRadius, double innerRadius, double width, int material, string kind) =>
        Add(new Prim
        {
            Type = PrimType.Ring, Center = center, Axis = axis.Normalized(), Radius = outerRadius, InnerRadius = innerRadius,
            HalfLength = width / 2, Material = material, Kind = kind,
        });

    public int AddLeaf(Vec3 center, double radius, double density, string kind) =>
        Add(new Prim
        {
            Type = PrimType.Leaf, Center = center, Radius = radius, Density = density, Material = Levels.Materials.Foliage,
            Kind = kind, Porous = true,
        });

    private int Add(Prim p)
    {
        _prims.Add(p);
        // Prims added after BuildGrid (e.g. the Thing) are entered into the broadphase right away.
        if (_cells.Length > 0) Insert(_prims.Count - 1);
        return _prims.Count - 1;
    }

    // ---- broadphase ---------------------------------------------------------------------------------------------

    private static Aabb ComputeBounds(Prim p)
    {
        double ex, ey, ez;
        if (p.Type == PrimType.Box)
        {
            Mat3 r = p.Rotation;
            Vec3 e = p.HalfExtents;
            ex = Math.Abs(r.M00) * e.X + Math.Abs(r.M01) * e.Y + Math.Abs(r.M02) * e.Z;
            ey = Math.Abs(r.M10) * e.X + Math.Abs(r.M11) * e.Y + Math.Abs(r.M12) * e.Z;
            ez = Math.Abs(r.M20) * e.X + Math.Abs(r.M21) * e.Y + Math.Abs(r.M22) * e.Z;
        }
        else if (p.Type == PrimType.Leaf)
        {
            ex = ey = ez = p.Radius;
        }
        else
        {
            Vec3 a = p.Axis;
            ex = Math.Abs(a.X) * p.HalfLength + Math.Sqrt(Math.Max(0, 1 - a.X * a.X)) * p.Radius;
            ey = Math.Abs(a.Y) * p.HalfLength + Math.Sqrt(Math.Max(0, 1 - a.Y * a.Y)) * p.Radius;
            ez = Math.Abs(a.Z) * p.HalfLength + Math.Sqrt(Math.Max(0, 1 - a.Z * a.Z)) * p.Radius;
        }
        Vec3 c = p.Center;
        return new(c.X - ex, c.Y - ey, c.Z - ez, c.X + ex, c.Y + ey, c.Z + ez);
    }

    private (int I0, int I1, int J0, int J1) GridRange(Aabb b) => (
        Math.Max(0, (int)Math.Floor(b.X0 - Origin)), Math.Min(_gridN - 1, (int)Math.Floor(b.X1 - Origin)),
        Math.Max(0, (int)Math.Floor(b.Y0 - Origin)), Math.Min(_gridN - 1, (int)Math.Floor(b.Y1 - Origin)));

    private void Insert(int index)
    {
        Prim p = _prims[index];
        p.Bounds = ComputeBounds(p);
        var (i0, i1, j0, j1) = GridRange(p.Bounds);
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++)
                _cells[j * _gridN + i].Add(index);
        if (_stamp.Length < _prims.Count) Array.Resize(ref _stamp, _prims.Count + 16);
    }

    /// <summary>Builds the broadphase grid (1 m cells). Call once after generation. Reference: <c>buildGrid()</c>.</summary>
    public void BuildGrid()
    {
        _gridN = (int)Math.Ceiling(Size);
        _cells = new List<int>[_gridN * _gridN];
        for (int i = 0; i < _cells.Length; i++) _cells[i] = new List<int>();
        _stamp = new int[_prims.Count + 16];
        _stampId = 1;
        for (int i = 0; i < _prims.Count; i++) Insert(i);
    }

    /// <summary>Moves a primitive (something that walks) and updates the broadphase. Reference: <c>movePrim(i, c)</c>.</summary>
    public void MovePrim(int index, Vec3 center)
    {
        Prim p = _prims[index];
        var (i0, i1, j0, j1) = GridRange(p.Bounds);
        for (int j = j0; j <= j1; j++)
            for (int i = i0; i <= i1; i++)
                _cells[j * _gridN + i].Remove(index);
        p.Center = center;
        Insert(index);
    }

    private List<int> CellList(double x, double y)
    {
        int i = (int)Math.Floor(x - Origin), j = (int)Math.Floor(y - Origin);
        if (i < 0 || j < 0 || i >= _gridN || j >= _gridN) return NoPrims;
        return _cells[j * _gridN + i];
    }

    // ---- heightfield ----------------------------------------------------------------------------------------------

    public double Height(double x, double y)
    {
        double fx = (x - Origin) / Resolution, fy = (y - Origin) / Resolution;
        int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
        if (ix < 0) ix = 0;
        if (iy < 0) iy = 0;
        if (ix > N - 2) ix = N - 2;
        if (iy > N - 2) iy = N - 2;
        double tx = MathUtil.Clamp(fx - ix, 0, 1), ty = MathUtil.Clamp(fy - iy, 0, 1);
        int k = iy * N + ix;
        float[] h = Heights;
        return h[k] * (1 - tx) * (1 - ty) + h[k + 1] * tx * (1 - ty) + h[k + N] * (1 - tx) * ty + h[k + N + 1] * tx * ty;
    }

    public Vec3 Normal(double x, double y)
    {
        double e = Resolution * 0.5;
        double dx = (Height(x + e, y) - Height(x - e, y)) / (2 * e);
        double dy = (Height(x, y + e) - Height(x, y - e)) / (2 * e);
        return new Vec3(-dx, -dy, 1).Normalized();
    }

    public int MaterialAt(double x, double y)
    {
        int ix = (int)MathUtil.Clamp(MathUtil.JsRound((x - Origin) / Resolution), 0, N - 1);
        int iy = (int)MathUtil.Clamp(MathUtil.JsRound((y - Origin) / Resolution), 0, N - 1);
        return Materials[iy * N + ix];
    }

    // ---- point queries ----------------------------------------------------------------------------------------------

    /// <summary>Penetration of point p into prim q, or null. Reference: <c>_penPrim(p, q)</c>.</summary>
    private static Contact? Penetration(Vec3 p, Prim q)
    {
        if (q.Type == PrimType.Box)
        {
            Vec3 l = q.Rotation.TransposeMultiply(p - q.Center), e = q.HalfExtents;
            double dx = e.X - Math.Abs(l.X), dy = e.Y - Math.Abs(l.Y), dz = e.Z - Math.Abs(l.Z);
            if (dx <= 0 || dy <= 0 || dz <= 0) return null;
            int ax = 0;
            double pen = dx;
            if (dy < pen) { ax = 1; pen = dy; }
            if (dz < pen) { ax = 2; pen = dz; }
            Vec3 nl = ax switch
            {
                0 => new(MathUtil.SignOrOne(l.X), 0, 0),
                1 => new(0, MathUtil.SignOrOne(l.Y), 0),
                _ => new(0, 0, MathUtil.SignOrOne(l.Z)),
            };
            return new Contact(pen, q.Rotation * nl);
        }
        if (q.Type is PrimType.Cylinder or PrimType.Ring)
        {
            Vec3 d = p - q.Center;
            double ax = Vec3.Dot(d, q.Axis);
            Vec3 rad = d - q.Axis * ax;
            double rr = rad.Length;
            if (Math.Abs(ax) >= q.HalfLength || rr >= q.Radius) return null;
            bool ring = q.Type == PrimType.Ring;
            if (ring && rr <= q.InnerRadius) return null;
            double outR = q.Radius - rr, capD = q.HalfLength - Math.Abs(ax), inR = ring ? rr - q.InnerRadius : 9;
            if (capD <= outR && capD <= inR) return new Contact(capD, q.Axis * MathUtil.SignOrOne(ax));
            Vec3 rn = rr > 1e-9 ? rad * (1 / rr) : Vec3.UnitX;
            if (outR <= inR) return new Contact(outR, rn);
            return new Contact(inR, rn * -1);
        }
        return null;
    }

    public Contact? Contact(Vec3 p)
    {
        Contact? best = null;
        double hz = Height(p.X, p.Y);
        if (p.Z < hz)
        {
            Vec3 n = Normal(p.X, p.Y);
            best = new Contact((hz - p.Z) * n.Z, n);
        }
        foreach (int i in CellList(p.X, p.Y))
        {
            Prim q = _prims[i];
            if (q.Porous || !q.Bounds.Contains(p)) continue;
            Contact? c = Penetration(p, q);
            if (c is { } cc && (best is null || cc.Depth > best.Value.Depth)) best = cc;
        }
        return best;
    }

    public bool SolidAt(Vec3 p)
    {
        if (p.Z < Height(p.X, p.Y)) return true;
        foreach (int i in CellList(p.X, p.Y))
        {
            Prim q = _prims[i];
            if (!q.Porous && Penetration(p, q) is not null) return true;
        }
        return false;
    }

    /// <summary>Inside the tall-grass layer (truth for scoring). Reference: <c>inGrass(p)</c>.</summary>
    public bool InGrass(Vec3 p) =>
        MaterialAt(p.X, p.Y) == Levels.Materials.TallGrass && p.Z < Height(p.X, p.Y) + GrassHeight + 0.05 && p.Z > Height(p.X, p.Y) - 0.08;

    /// <summary>Reference: <c>vegetationAt(p, tol)</c>.</summary>
    public bool VegetationAt(Vec3 p, double tolerance = 0)
    {
        if (MaterialAt(p.X, p.Y) == Levels.Materials.TallGrass && p.Z < Height(p.X, p.Y) + GrassHeight + tolerance) return true;
        foreach (int i in CellList(p.X, p.Y))
        {
            Prim q = _prims[i];
            if (q.Type == PrimType.Leaf && (p - q.Center).Length < q.Radius + tolerance) return true;
        }
        return false;
    }

    // ---- rays ---------------------------------------------------------------------------------------------------------

    /// <summary>Ray (origin outside) against one prim. Reference: <c>_rayPrim(o, d, q, tmax, rng)</c>.</summary>
    private static RayHit? RayPrim(Vec3 o, Vec3 d, Prim q, double tMax, Rng? rng)
    {
        switch (q.Type)
        {
            case PrimType.Box:
            {
                Vec3 olv = q.Rotation.TransposeMultiply(o - q.Center), dlv = q.Rotation.TransposeMultiply(d), ev = q.HalfExtents;
                Span<double> ol = stackalloc double[] { olv.X, olv.Y, olv.Z };
                Span<double> dl = stackalloc double[] { dlv.X, dlv.Y, dlv.Z };
                Span<double> e = stackalloc double[] { ev.X, ev.Y, ev.Z };
                double t0 = -1e9, t1 = 1e9, sg = 1;
                int ax = -1;
                for (int k = 0; k < 3; k++)
                {
                    if (Math.Abs(dl[k]) < 1e-12)
                    {
                        if (Math.Abs(ol[k]) > e[k]) return null;
                        continue;
                    }
                    double ta = (-e[k] - ol[k]) / dl[k], tb = (e[k] - ol[k]) / dl[k], s = -1;
                    if (ta > tb) { (ta, tb) = (tb, ta); s = 1; }
                    if (ta > t0) { t0 = ta; ax = k; sg = s; }
                    if (tb < t1) t1 = tb;
                    if (t0 > t1) return null;
                }
                if (t0 < 1e-4 || t0 > tMax || ax < 0) return null;
                Vec3 nl = ax == 0 ? new(sg, 0, 0) : ax == 1 ? new(0, sg, 0) : new(0, 0, sg);
                return new RayHit(t0, q.Rotation * nl, q.Material, false);
            }
            case PrimType.Cylinder:
            case PrimType.Ring:
            {
                Vec3 op = o - q.Center;
                double oa = Vec3.Dot(op, q.Axis), da = Vec3.Dot(d, q.Axis);
                Vec3 opp = op - q.Axis * oa, dpp = d - q.Axis * da;
                bool ring = q.Type == PrimType.Ring;
                double bestT = 0;
                Vec3 bestN = default;
                bool found = false;

                void TryT(double t, Vec3 n)
                {
                    if (t > 1e-4 && t <= tMax && (!found || t < bestT)) { bestT = t; bestN = n; found = true; }
                }

                void Side(double r, bool inner)
                {
                    double a = Vec3.Dot(dpp, dpp);
                    if (a < 1e-12) return;
                    double bq = 2 * Vec3.Dot(opp, dpp), cq = Vec3.Dot(opp, opp) - r * r, disc = bq * bq - 4 * a * cq;
                    if (disc < 0) return;
                    double sq = Math.Sqrt(disc);
                    for (int s = 0; s < 2; s++)
                    {
                        double t = s == 0 ? (-bq - sq) / (2 * a) : (-bq + sq) / (2 * a);
                        if (Math.Abs(oa + t * da) > q.HalfLength) continue;
                        Vec3 n = (opp + dpp * t) * (1 / r);
                        TryT(t, inner ? n * -1 : n);
                    }
                }

                Side(q.Radius, false);
                if (ring) Side(q.InnerRadius, true);
                if (Math.Abs(da) > 1e-12)
                {
                    for (int s = -1; s <= 1; s += 2)
                    {
                        double t = (s * q.HalfLength - oa) / da;
                        double rr = (opp + dpp * t).Length;
                        if (rr <= q.Radius && (!ring || rr >= q.InnerRadius)) TryT(t, q.Axis * s);
                    }
                }
                return found ? new RayHit(bestT, bestN, q.Material, false) : null;
            }
            case PrimType.Leaf:
            {
                Vec3 oc = o - q.Center;
                double b = Vec3.Dot(oc, d), c = Vec3.Dot(oc, oc) - q.Radius * q.Radius, disc = b * b - c;
                if (disc <= 0) return null;
                double sq = Math.Sqrt(disc), t0 = Math.Max(1e-4, -b - sq), t1 = -b + sq;
                if (t1 <= t0 || t0 > tMax) return null;
                double len = t1 - t0, pHit = 1 - Math.Exp(-q.Density * len);
                double u = rng?.NextDouble() ?? 0.5;
                if (u > pHit) return null;
                double t = t0 - Math.Log(1 - u / pHit * pHit) / q.Density;
                if (t > tMax) return null;
                return new RayHit(t, d * -1, q.Material, true);
            }
            default:
                return null;
        }
    }

    public RayHit? RayAll(Vec3 o, Vec3 d, double tMax, Rng? rng)
    {
        RayHit? best = null;
        // Primitives along the ray: broadphase cells sampled every 10 cm, each prim tested once (stamp).
        _stampId++;
        int steps = (int)Math.Ceiling(tMax / 0.1);
        for (int s = 0; s <= steps; s++)
        {
            double t = Math.Min(tMax, s * 0.1);
            foreach (int pi in CellList(o.X + d.X * t, o.Y + d.Y * t))
            {
                if (_stamp[pi] == _stampId) continue;
                _stamp[pi] = _stampId;
                RayHit? h = RayPrim(o, d, _prims[pi], best?.T ?? tMax, rng);
                if (h is not null) best = h;
            }
        }
        // Heightfield march, stopping at the best primitive hit.
        double lim = best?.T ?? tMax;
        double tt = 0.01, prevT = tt;
        for (int it = 0; it < 500 && tt < lim; it++)
        {
            double x = o.X + d.X * tt, y = o.Y + d.Y * tt, z = o.Z + d.Z * tt;
            double gap = z - Height(x, y);
            if (gap <= 0)
            {
                double a = prevT, b = tt;
                for (int k = 0; k < 7; k++)
                {
                    double m = (a + b) / 2;
                    if (o.Z + d.Z * m - Height(o.X + d.X * m, o.Y + d.Y * m) > 0) a = m; else b = m;
                }
                double hx = o.X + d.X * b, hy = o.Y + d.Y * b;
                return new RayHit(b, Normal(hx, hy), MaterialAt(hx, hy), false);
            }
            double step = MathUtil.Clamp(gap * 0.5, 0.008, 0.03);
            if (rng is not null && gap < GrassHeight && MaterialAt(x, y) == Levels.Materials.TallGrass
                && rng.NextDouble() < 1 - Math.Exp(-GrassDensity * step))
                return new RayHit(tt, d * -1, Levels.Materials.TallGrass, true);
            prevT = tt;
            tt += step;
        }
        return best;
    }

    /// <summary>Distance to the first hit, or -1. Reference: <c>raycast(o, d, tmax)</c>.</summary>
    public double Raycast(Vec3 o, Vec3 d, double tMax) => RayAll(o, d, tMax, null)?.T ?? -1;

    public double TopAt(double x, double y)
    {
        double z = Height(x, y);
        Vec3 o = new(x, y, 6), d = new(0, 0, -1);
        foreach (int i in CellList(x, y))
        {
            Prim q = _prims[i];
            if (q.Kind is "ceiling" or "thing") continue;
            if (q.Type == PrimType.Leaf)
            {
                double dx = x - q.Center.X, dy = y - q.Center.Y, r2 = q.Radius * q.Radius - dx * dx - dy * dy;
                if (r2 > 0) z = Math.Max(z, q.Center.Z + Math.Sqrt(r2) * 0.8);
                continue;
            }
            Aabb b = q.Bounds;
            if (x < b.X0 || x > b.X1 || y < b.Y0 || y > b.Y1) continue;
            RayHit? h = RayPrim(o, d, q, 7, null);
            if (h is not null) z = Math.Max(z, 6 - h.Value.T);
        }
        return z;
    }
}
