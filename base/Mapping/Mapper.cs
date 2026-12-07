using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Base.Mapping;

/// <summary>Local plane fit around a cell (PCA of its neighbours). <see cref="Normal"/> is null where the neighbourhood
/// is not planar (grass, edges, too few points). Reference: the entries of <c>nrmCache</c> / <c>mgN</c>.</summary>
public sealed class PlaneFit
{
    public required int Frame { get; init; }
    public required Vec3? Normal { get; init; }
    /// <summary>Planarity 0..1 (1 - smallest / middle eigenvalue).</summary>
    public required double Planarity { get; init; }
    public required Vec3? Mean { get; init; }
    public required int Neighbours { get; init; }
    /// <summary>Standard deviation off the plane [m].</summary>
    public required double Sigma { get; init; }
}

/// <summary>What the map thinks a cell is, from the dToF evidence alone (camera fusion comes in M6).</summary>
public enum CellClass { Surface = 0, Vegetation = 1, Uncertain = 2 }

/// <summary>Display filters applied to the cells (never deletes them). Reference: <c>mapper.refine</c>.</summary>
public sealed record MapRefinement(double MinConfidence = 0.12, bool Outliers = true, bool Smooth = true, bool Priority = true, bool Layers = true)
{
    public static readonly MapRefinement Default = new();
}

/// <summary>A chunk's surface ready to draw: triangle corners (9 floats per triangle) and their cells.</summary>
public sealed record ChunkMesh(float[] Positions, int[] Slots)
{
    public int Triangles => Slots.Length / 3;
}

/// <summary>Shown cells as points: <see cref="Count"/> positions (3 floats each) and their cells.</summary>
public sealed record PointCloud(float[] Positions, int[] Slots, int Count);

/// <summary>
/// The base station's map, built only from received dToF packets placed with the pose the robot sent (or the scan
/// matcher's corrected pose). Sparse 3D occupancy in log-odds; one point per cell (the footprint-weighted mean of the
/// hits in it); a surface of triangles taken straight from the 8x8 zone grid of each frame; carving (rays through a
/// cell lower its log-odds) removes phantoms and stale points. Port of <c>Mapper</c> in reference/core.js.
/// Not ported here: the truth scores (<c>truthError, stats</c>; they use the terrain, so they live in tests and the
/// debug view) and the camera evidence (M6).
/// </summary>
public sealed class Mapper
{
    public const double Iso = 0.4, LogHit = 0.85, LogMiss = 0.35, LogMin = -2, LogMax = 3.5;
    /// <summary>Beyond this range [m] the 8x8 grid is too sparse to triangulate: points only.</summary>
    public const double TriangleRange = 2.5;
    private const double CoarseCell = 0.15, MomentCell = 0.05;

    public MapBounds Bounds { get; }
    public double Resolution { get; }
    /// <summary>Cells under 3 cm: neighbourhood statistics come from a 5 cm grid of moments instead.</summary>
    public bool Fine { get; }
    public bool ConeCarving { get; }
    public MapRefinement? Refine { get; set; } = MapRefinement.Default;

    private readonly double _ox, _oy, _oz;
    private readonly int _nx, _ny, _nz, _chunk, _ncx, _ncy;

    // per cell (slot), in creation order
    private float[] _l, _s, _w, _foot, _xsig, _snr, _refl, _mgP;
    private ushort[] _cnt, _miss, _multi, _nx2;
    private long[] _vid;
    private int[] _lf;
    private byte[] _mgOn;
    private List<int>[] _tc;
    private int _cap;

    private readonly Dictionary<long, int> _map = new();
    private readonly Dictionary<long, List<int>> _coarse = new();
    private readonly Dictionary<long, Moments> _mg = new();
    private readonly Dictionary<long, PlaneFit> _mgN = new();
    private readonly Dictionary<int, PlaneFit> _nrmCache = new();
    private readonly Dictionary<int, (int Frame, bool Value)> _nmsCache = new();
    private readonly HashSet<(int, int, int)> _tris = new();
    private readonly Dictionary<int, List<(int A, int B, int C)>> _chunkTris = new();
    private readonly List<int> _chunkOrder = new();
    private readonly HashSet<int> _dirty = new();
    private readonly Dictionary<(int, int), int> _dark = new();

    private float[] _raw = Array.Empty<float>(), _rawA = Array.Empty<float>();

    /// <summary>Cells.</summary>
    public int Count { get; private set; }
    public int Frames { get; private set; }
    public long Hits { get; private set; }
    /// <summary>Bumps whenever a cell appears, disappears or moves noticeably (for redraws).</summary>
    public long Version { get; private set; }
    /// <summary>Raw measured targets archived.</summary>
    public int RawCount { get; private set; }
    /// <summary>Tracks the lowest recent body height minus 0.11 m: the floor under the robot. Null before a frame.</summary>
    public double? FloorZ { get; private set; }
    public int TriangleCount => _tris.Count;
    public List<Vec3> Trail { get; } = new();

    private sealed class Moments
    {
        public readonly double[] A = new double[10];
        public int Rep, RepC, Lf;
    }

    public Mapper(MapBounds bounds, double resolution, bool coneCarving = true)
    {
        Bounds = bounds;
        Resolution = resolution;
        ConeCarving = coneCarving;
        _ox = bounds.Origin; _oy = bounds.Origin; _oz = bounds.ZOrigin;
        _nx = (int)MathUtil.JsRound(bounds.Size / resolution); _ny = _nx; _nz = (int)MathUtil.JsRound(bounds.Height / resolution);
        _chunk = Math.Max(16, (int)MathUtil.JsRound(0.8 / resolution));
        Fine = resolution < 0.029;
        _ncx = (_nx + _chunk - 1) / _chunk; _ncy = (_ny + _chunk - 1) / _chunk;
        _l = _s = _w = _foot = _xsig = _snr = _refl = _mgP = Array.Empty<float>();
        _cnt = _miss = _multi = _nx2 = Array.Empty<ushort>();
        _vid = Array.Empty<long>(); _lf = Array.Empty<int>(); _mgOn = Array.Empty<byte>(); _tc = Array.Empty<List<int>>();
        Grow(65536);
    }

    private void Grow(int n)
    {
        Array.Resize(ref _l, n); Array.Resize(ref _s, n * 3); Array.Resize(ref _cnt, n); Array.Resize(ref _vid, n); Array.Resize(ref _lf, n);
        Array.Resize(ref _w, n); Array.Resize(ref _miss, n); Array.Resize(ref _foot, n); Array.Resize(ref _xsig, n); Array.Resize(ref _snr, n);
        Array.Resize(ref _refl, n); Array.Resize(ref _multi, n); Array.Resize(ref _nx2, n); Array.Resize(ref _mgP, n * 3); Array.Resize(ref _mgOn, n);
        Array.Resize(ref _tc, n);
        _cap = n;
    }

    // ---- cell evidence (read-only views) ----
    /// <summary>Floor area the map covers [m²]: <paramref name="cell"/>-sized squares holding an occupied cell within
    /// 10 cm of the floor. Not in the reference (mission objective).</summary>
    /// <summary>Occupied cells whose mean hit position lies inside the box (min, max corners).</summary>
    public int CountIn(Vec3 min, Vec3 max)
    {
        int n = 0;
        for (int s = 0; s < Count; s++)
        {
            if (!Occupied(s)) continue;
            Vec3 p = Position(s);
            if (p.X >= min.X && p.X <= max.X && p.Y >= min.Y && p.Y <= max.Y && p.Z >= min.Z && p.Z <= max.Z) n++;
        }
        return n;
    }

    public double FloorArea(double cell = 0.25)
    {
        if (FloorZ is not double fz) return 0;
        var squares = new HashSet<long>();
        for (int s = 0; s < Count; s++)
        {
            if (!Occupied(s)) continue;
            Vec3 p = Position(s);
            if (p.Z > fz + 0.1) continue;
            squares.Add((long)Math.Floor(p.X / cell) * 1_000_003L + (long)Math.Floor(p.Y / cell));
        }
        return squares.Count * cell * cell;
    }

    public double LogOdds(int s) => _l[s];
    public bool Occupied(int s) => _l[s] > Iso;
    public long VoxelId(int s) => _vid[s];
    public int HitCount(int s) => _cnt[s];
    public int MissCount(int s) => _miss[s];
    public int MultiCount(int s) => _multi[s];
    public double Weight(int s) => _w[s];
    public double Footprint(int s) => _foot[s];
    public double ExcessSigma(int s) => _xsig[s];
    public double Signal(int s) => _snr[s];
    public double Reflectance(int s) => _refl[s];
    public int LastFrame(int s) => _lf[s];
    /// <summary>Weighted sum of the hit positions (the mean is this over <see cref="Weight"/>).</summary>
    public Vec3 PositionSum(int s) => new(_s[s * 3], _s[s * 3 + 1], _s[s * 3 + 2]);

    /// <summary>Dark-floor memory: 25 cm squares where zones that should have seen the floor got no return
    /// (water, black rubber, a hole), with how often. Sorted by square.</summary>
    public List<((int I, int J) Square, int Count)> DarkSquares()
    {
        var list = new List<((int, int), int)>();
        foreach (var kv in _dark) list.Add((kv.Key, kv.Value));
        list.Sort((a, b) => a.Item1.CompareTo(b.Item1));
        return list;
    }

    public int DarkCount(Vec3 p) =>
        _dark.TryGetValue(((int)Math.Floor((p.X - _ox) / 0.25), (int)Math.Floor((p.Y - _oy) / 0.25)), out int c) ? c : 0;

    /// <summary>Chunks with triangles, in the order they first got one.</summary>
    public IReadOnlyList<int> Chunks => _chunkOrder;

    /// <summary>Chunks whose triangles or cells changed since the last call, sorted.</summary>
    public int[] TakeDirtyChunks()
    {
        var a = new int[_dirty.Count];
        _dirty.CopyTo(a);
        Array.Sort(a);
        _dirty.Clear();
        return a;
    }

    /// <summary>Raw archive entry i: position, and (footprint, excess sigma, reflectance, target index (+0.5 if the
    /// zone had several)).</summary>
    public (Vec3 Position, float Footprint, float ExcessSigma, float Reflectance, float Target) Raw(int i) =>
        (new Vec3(_raw[i * 3], _raw[i * 3 + 1], _raw[i * 3 + 2]), _rawA[i * 4], _rawA[i * 4 + 1], _rawA[i * 4 + 2], _rawA[i * 4 + 3]);

    // ---- indexing ----
    private long Id(int i, int j, int k) => ((long)k * _ny + j) * _nx + i;

    private int ChunkOf(int i, int j, int k) => ((k / _chunk) * _ncy + j / _chunk) * _ncx + i / _chunk;

    private bool Vox(Vec3 p, out int i, out int j, out int k)
    {
        i = (int)Math.Floor((p.X - _ox) / Resolution);
        j = (int)Math.Floor((p.Y - _oy) / Resolution);
        k = (int)Math.Floor((p.Z - _oz) / Resolution);
        return !(i < 0 || j < 0 || k < 0 || i >= _nx || j >= _ny || k >= _nz);
    }

    private static long CoarseKey(long i, long j, long k) => (k * 4096 + j) * 4096 + i;

    private long CoarseKeyOfVoxel(int i, int j, int k)
    {
        double f = CoarseCell / Resolution;
        return CoarseKey((long)Math.Floor(i / f), (long)Math.Floor(j / f), (long)Math.Floor(k / f));
    }

    private (long I, long J, long K) CoarseIjk(Vec3 p) =>
        ((long)Math.Floor((p.X - _ox) / CoarseCell), (long)Math.Floor((p.Y - _oy) / CoarseCell), (long)Math.Floor((p.Z - _oz) / CoarseCell));

    private int Slot(int i, int j, int k)
    {
        long id = Id(i, j, k);
        if (_map.TryGetValue(id, out int s)) return s;
        if (Count >= _cap) Grow(_cap * 2);
        s = Count++;
        _map[id] = s; _vid[s] = id; _l[s] = 0; _cnt[s] = 0; _w[s] = 0; _miss[s] = 0; _foot[s] = 99; _nx2[s] = 0;
        _tc[s] = new List<int>(2) { ChunkOf(i, j, k) };
        _s[s * 3] = _s[s * 3 + 1] = _s[s * 3 + 2] = 0;
        long ck = CoarseKeyOfVoxel(i, j, k);
        if (!_coarse.TryGetValue(ck, out var cl)) _coarse[ck] = cl = new List<int>();
        cl.Add(s);
        return s;
    }

    /// <summary>Cell mean. Reference: <c>pos(s)</c>.</summary>
    public Vec3 Position(int s)
    {
        double c = _w[s] == 0 ? 1 : _w[s];
        return new Vec3(_s[s * 3] / c, _s[s * 3 + 1] / c, _s[s * 3 + 2] / c);
    }

    private void Touch(int s)
    {
        foreach (int c in _tc[s]) _dirty.Add(c);
    }

    // ---- 5 cm moment grid (fine mode only) ----
    private long MomentKey(double x, double y, double z) =>
        ((long)Math.Floor((z - _oz) / MomentCell) * 2048 + (long)Math.Floor((y - _oy) / MomentCell)) * 2048 + (long)Math.Floor((x - _ox) / MomentCell);

    private void MomentAdd(double x, double y, double z, double sg, int s)
    {
        long key = MomentKey(x, y, z);
        if (!_mg.TryGetValue(key, out var m)) _mg[key] = m = new Moments { Rep = s };
        double[] a = m.A;
        a[0] += sg; a[1] += sg * x; a[2] += sg * y; a[3] += sg * z;
        a[4] += sg * x * x; a[5] += sg * x * y; a[6] += sg * x * z; a[7] += sg * y * y; a[8] += sg * y * z; a[9] += sg * z * z;
        if (sg > 0)
        {
            if (_cnt[s] >= m.RepC || _l[m.Rep] <= Iso) { m.Rep = s; m.RepC = _cnt[s]; }
            m.Lf = Math.Max(m.Lf, _lf[s]);
        }
    }

    private void MomentSync(int s)
    {
        if (!Fine) return;
        float[] p = _mgP;
        int i = s * 3;
        if (_mgOn[s] != 0) MomentAdd(p[i], p[i + 1], p[i + 2], -1, s);
        if (_l[s] > Iso)
        {
            double c = _w[s] == 0 ? 1 : _w[s];
            p[i] = (float)(_s[i] / c); p[i + 1] = (float)(_s[i + 1] / c); p[i + 2] = (float)(_s[i + 2] / c);
            MomentAdd(p[i], p[i + 1], p[i + 2], 1, s);
            _mgOn[s] = 1;
        }
        else _mgOn[s] = 0;
    }

    private PlaneFit MomentNormal(double x, double y, double z)
    {
        long i0 = (long)Math.Floor((x - _ox) / MomentCell), j0 = (long)Math.Floor((y - _oy) / MomentCell), k0 = (long)Math.Floor((z - _oz) / MomentCell);
        long key = (k0 * 2048 + j0) * 2048 + i0;
        if (_mgN.TryGetValue(key, out var hit) && Frames - hit.Frame < 30) return hit;
        Span<double> a = stackalloc double[10];
        for (long dk = -1; dk <= 1; dk++)
            for (long dj = -1; dj <= 1; dj++)
                for (long di = -1; di <= 1; di++)
                {
                    if (!_mg.TryGetValue(((k0 + dk) * 2048 + j0 + dj) * 2048 + i0 + di, out var m)) continue;
                    for (int q = 0; q < 10; q++) a[q] += m.A[q];
                }
        int nb = (int)MathUtil.JsRound(a[0]);
        Vec3? n = null, mm = null;
        double plan = 0, sd = 0;
        if (nb >= 5)
        {
            var mean = new Vec3(a[1] / a[0], a[2] / a[0], a[3] / a[0]);
            mm = mean;
            Span<double> c = stackalloc double[9];
            c[0] = a[4] - a[0] * mean.X * mean.X; c[1] = a[5] - a[0] * mean.X * mean.Y; c[2] = a[6] - a[0] * mean.X * mean.Z;
            c[4] = a[7] - a[0] * mean.Y * mean.Y; c[5] = a[8] - a[0] * mean.Y * mean.Z; c[8] = a[9] - a[0] * mean.Z * mean.Z;
            c[3] = c[1]; c[6] = c[2]; c[7] = c[5];
            var (val, vec) = LinearAlgebra.Eig3(c);
            plan = val[1] > 1e-9 ? MathUtil.Clamp(1 - val[0] / val[1], 0, 1) : 0;
            if (val[0] < 0.15 * val[1] && val[1] > 1e-6) n = vec[0];
            sd = Math.Sqrt(Math.Max(0, val[0]) / nb);
        }
        var res = new PlaneFit { Frame = Frames, Normal = n, Planarity = plan, Mean = mm, Neighbours = nb, Sigma = sd };
        _mgN[key] = res;
        return res;
    }

    // ---- raw archive ----
    private void AddRaw(Vec3 p, double foot, double xs, double snr, double refl, int t, int nt)
    {
        if (RawCount * 3 >= _raw.Length)
        {
            int cap = Math.Max(65536, _raw.Length / 3 * 2);
            Array.Resize(ref _raw, cap * 3);
            Array.Resize(ref _rawA, cap * 4);
        }
        int i = RawCount++;
        _raw[i * 3] = (float)p.X; _raw[i * 3 + 1] = (float)p.Y; _raw[i * 3 + 2] = (float)p.Z;
        _rawA[i * 4] = (float)foot; _rawA[i * 4 + 1] = (float)xs; _rawA[i * 4 + 2] = (float)refl; _rawA[i * 4 + 3] = (float)(t + (nt > 1 ? 0.5 : 0));
        _ = snr; // archived in the reference's signature but not stored there either
    }

    // ---- refinement for display (the cells themselves are never deleted by this) ----

    private PlaneFit? Fit(int s)
    {
        if (_nrmCache.TryGetValue(s, out var pc)) return pc;
        NormalAt(s);
        return _nrmCache.TryGetValue(s, out pc) ? pc : null;
    }

    /// <summary>The cached plane fit of a cell, if any (no new fit). Reference: <c>nrmCache.get(s)</c>.</summary>
    public PlaneFit? CachedFit(int s) => _nrmCache.TryGetValue(s, out var pc) ? pc : null;

    /// <summary>Confidence 0..1: seen often, never contradicted, seen up close, a tight range, and backed by
    /// neighbours. Reference: <c>conf(s)</c>.</summary>
    public double Confidence(int s)
    {
        int h = _cnt[s];
        if (h == 0) return 0;
        PlaneFit? pc = Fit(s);
        int nb = pc?.Neighbours ?? 0;
        double ratio = (double)h / (h + _miss[s]);
        return Math.Sqrt(1 - Math.Exp(-h / 3.0)) * ratio * Math.Pow(MathUtil.Clamp(0.06 / _foot[s], 0.2, 1), 0.3)
               / Math.Sqrt(1 + _xsig[s] / 0.03) * MathUtil.Clamp((nb - 1) / 5.0, 0, 1);
    }

    /// <summary>Statistical outlier: too few neighbours within 20 cm, or more than 2.5 sigma (at least 2.5 cm) off
    /// the local plane. Reference: <c>outlier(s)</c>.</summary>
    public bool Outlier(int s)
    {
        PlaneFit? pc = Fit(s);
        if (pc is null || pc.Neighbours < 4) return true;
        if (pc.Normal is Vec3 n && pc.Mean is Vec3 m)
        {
            Vec3 q = Position(s);
            double d = Math.Abs((q.X - m.X) * n.X + (q.Y - m.Y) * n.Y + (q.Z - m.Z) * n.Z);
            if (d > Math.Max(0.025, 2.5 * pc.Sigma)) return true;
        }
        return false;
    }

    /// <summary>A second, weaker copy of a surface a few cm off along its normal (pose drift on a later pass): the
    /// better-supported layer wins. Off for fine cells. Reference: <c>shadowed(s)</c>.</summary>
    public bool Shadowed(int s)
    {
        if (Fine) return false;
        if (_nmsCache.TryGetValue(s, out var hc) && Frames - hc.Frame < 45) return hc.Value;
        bool v = false;
        PlaneFit? pc = Fit(s);
        if (pc?.Normal is Vec3 n)
        {
            Vec3 q = Position(s);
            double me = _cnt[s] * Confidence(s);
            var c = CoarseIjk(q);
            for (long dk = -1; dk <= 1 && !v; dk++)
                for (long dj = -1; dj <= 1 && !v; dj++)
                    for (long di = -1; di <= 1 && !v; di++)
                    {
                        if (!_coarse.TryGetValue(CoarseKey(c.I + di, c.J + dj, c.K + dk), out var cl)) continue;
                        foreach (int u in cl)
                        {
                            if (u == s || _l[u] <= Iso) continue;
                            Vec3 t = Position(u);
                            double dx = t.X - q.X, dy = t.Y - q.Y, dz = t.Z - q.Z, along = dx * n.X + dy * n.Y + dz * n.Z;
                            if (Math.Abs(along) < 0.025 || Math.Abs(along) > 0.14) continue;
                            double lat = MathUtil.Hypot(dx - along * n.X, dy - along * n.Y, dz - along * n.Z);
                            if (lat > 0.06) continue;
                            if (_nrmCache.TryGetValue(u, out var pu) && pu.Normal is Vec3 nu && Math.Abs(nu.X * n.X + nu.Y * n.Y + nu.Z * n.Z) < 0.8) continue;
                            if (_cnt[u] * Confidence(u) > me * 1.5) { v = true; break; }
                        }
                    }
        }
        _nmsCache[s] = (Frames, v);
        return v;
    }

    /// <summary>Whether a cell is drawn: occupied and through the refinement filters. Reference: <c>show(s)</c>.</summary>
    public bool Show(int s)
    {
        if (_l[s] <= Iso) return false;
        MapRefinement? r = Refine;
        if (r is null) return true;
        if (r.Outliers && Outlier(s)) return false;
        if (r.Layers && Shadowed(s)) return false;
        return !(r.MinConfidence > 0) || Confidence(s) >= r.MinConfidence;
    }

    /// <summary>Display position: on a clearly planar patch, pulled onto the fitted plane. Reference: <c>dispPos</c>.
    /// <paramref name="single"/>: the reference writes into a Float32Array (the point cloud), which rounds the mean
    /// before the plane step and the result after it.</summary>
    public Vec3 DisplayPosition(int s, bool single = false)
    {
        Vec3 p = Position(s);
        if (single) p = new Vec3((float)p.X, (float)p.Y, (float)p.Z);
        MapRefinement? r = Refine;
        if (r is null || !r.Smooth) return p;
        if (!_nrmCache.TryGetValue(s, out var pc) || pc.Normal is not Vec3 n || pc.Mean is not Vec3 m || pc.Planarity < 0.8 || pc.Neighbours < 6) return p;
        double d = (p.X - m.X) * n.X + (p.Y - m.Y) * n.Y + (p.Z - m.Z) * n.Z;
        p = new Vec3(p.X - d * n.X, p.Y - d * n.Y, p.Z - d * n.Z);
        if (single) p = new Vec3((float)p.X, (float)p.Y, (float)p.Z);
        return p;
    }

    /// <summary>Surface / vegetation / uncertain from the dToF evidence (no truth). Camera votes join in M6.
    /// Reference: <c>classify(s)</c> without camera data = <c>classifyTof(s)</c>.</summary>
    public CellClass Classify(int s)
    {
        int h = _cnt[s];
        if (h == 0) return CellClass.Uncertain;
        double v = TofScoreOf(s, h);
        return v > 0.9 ? CellClass.Vegetation : v < 0.4 ? CellClass.Surface : CellClass.Uncertain;
    }

    /// <summary>Vegetation score from range spread, flicker, multiple echoes and a ragged shape; -1 for an empty
    /// cell. Reference: <c>tofScore(s)</c>.</summary>
    public double TofScore(int s) => _cnt[s] == 0 ? -1 : TofScoreOf(s, _cnt[s]);

    private double TofScoreOf(int s, int h)
    {
        double xs = _xsig[s], ratio = (double)h / (h + _miss[s]), mu = (double)_multi[s] / h;
        PlaneFit? pc = Fit(s);
        double plan = pc is null ? 0.5 : pc.Planarity;
        return MathUtil.Clamp((xs - 0.02) / 0.05, 0, 1.5) + 0.6 * MathUtil.Clamp((0.6 - ratio) / 0.4, 0, 1) + 0.5 * mu + 0.5 * MathUtil.Clamp((0.85 - plan) / 0.4, 0, 1);
    }

    /// <summary>Nearest occupied cell mean within <paramref name="maxDistance"/> (fine mode: nearest mean of the 5 cm
    /// moment grid); -1 if none. Reference: <c>nearest(p, rmax, out, minFrame)</c>.</summary>
    public int Nearest(Vec3 p, double maxDistance, out Vec3 at, int minFrame = -1)
    {
        at = default;
        if (Fine)
        {
            long i0 = (long)Math.Floor((p.X - _ox) / MomentCell), j0 = (long)Math.Floor((p.Y - _oy) / MomentCell), k0 = (long)Math.Floor((p.Z - _oz) / MomentCell);
            long r = Math.Min(4, (long)Math.Ceiling(maxDistance / MomentCell));
            int bestF = -1;
            double bdF = maxDistance * maxDistance, bx = 0, by = 0, bz = 0;
            for (long dk = -r; dk <= r; dk++)
                for (long dj = -r; dj <= r; dj++)
                    for (long di = -r; di <= r; di++)
                    {
                        if (!_mg.TryGetValue(((k0 + dk) * 2048 + j0 + dj) * 2048 + i0 + di, out var m) || m.A[0] < 0.5 || m.Lf < minFrame) continue;
                        double x = m.A[1] / m.A[0], y = m.A[2] / m.A[0], z = m.A[3] / m.A[0];
                        double d2 = (x - p.X) * (x - p.X) + (y - p.Y) * (y - p.Y) + (z - p.Z) * (z - p.Z);
                        if (d2 < bdF && _l[m.Rep] > Iso) { bdF = d2; bestF = m.Rep; bx = x; by = y; bz = z; }
                    }
            if (bestF >= 0) at = new Vec3(bx, by, bz);
            return bestF;
        }
        var c = CoarseIjk(p);
        int best = -1;
        double bd = maxDistance * maxDistance;
        for (long dk = -1; dk <= 1; dk++)
            for (long dj = -1; dj <= 1; dj++)
                for (long di = -1; di <= 1; di++)
                {
                    if (!_coarse.TryGetValue(CoarseKey(c.I + di, c.J + dj, c.K + dk), out var cl)) continue;
                    foreach (int s in cl)
                    {
                        if (_l[s] <= Iso || _lf[s] < minFrame) continue;
                        double n = _w[s] == 0 ? 1 : _w[s];
                        double dx = _s[s * 3] / n - p.X, dy = _s[s * 3 + 1] / n - p.Y, dz = _s[s * 3 + 2] / n - p.Z;
                        double d2 = dx * dx + dy * dy + dz * dz;
                        if (d2 < bd) { bd = d2; best = s; }
                    }
                }
        if (best >= 0) at = Position(best);
        return best;
    }

    /// <summary>Local plane normal at a cell from its neighbours (PCA), cached for 90 frames (30 in fine mode); null
    /// if not planar. Reference: <c>normalAt(s)</c>.</summary>
    /// <summary>
    /// Height of the floor around <paramref name="p"/>: occupied cells within <paramref name="radius"/> horizontally
    /// and <paramref name="reach"/> vertically, the densest 2 cm height band (a floor is many cells at one height,
    /// a wall spreads over all heights), refined to the median of the cells within 3 cm of it. With
    /// <paramref name="prior"/> &gt; 0 a band's count is weighted by a Gaussian of its distance from p.Z: next to a
    /// crate, the floor near the estimate beats the crate's denser top 30 cm up. With <paramref name="spread"/> &gt; 0 a
    /// cell also counts less the farther it is from the foot horizontally (Gaussian): next to a step, the floor the
    /// foot stands on beats the lower floor beside it. Null with fewer than
    /// <paramref name="minCells"/> cells in the chosen band. Read-only: touches no cache. Not in the reference.
    /// </summary>
    public double? FloorAround(Vec3 p, double radius, double reach, int minCells = 4, double prior = 0, double spread = 0)
    {
        var c = CoarseIjk(p);
        long rxy = (long)Math.Ceiling(radius / CoarseCell), rz = (long)Math.Ceiling(reach / CoarseCell);
        var zs = new List<double>();
        var ws = new List<double>();
        for (long dk = -rz; dk <= rz; dk++)
            for (long dj = -rxy; dj <= rxy; dj++)
                for (long di = -rxy; di <= rxy; di++)
                {
                    if (!_coarse.TryGetValue(CoarseKey(c.I + di, c.J + dj, c.K + dk), out var cl)) continue;
                    foreach (int s in cl)
                    {
                        if (_l[s] <= Iso) continue;
                        Vec3 q = Position(s);
                        double r2 = (q.X - p.X) * (q.X - p.X) + (q.Y - p.Y) * (q.Y - p.Y);
                        if (Math.Abs(q.Z - p.Z) > reach || r2 > radius * radius) continue;
                        zs.Add(q.Z);
                        ws.Add(spread > 0 ? Math.Exp(-0.5 * r2 / (spread * spread)) : 1);
                    }
                }
        if (zs.Count < minCells) return null;
        const double Band = 0.02;
        int nb = (int)Math.Ceiling(2 * reach / Band) + 1;
        var hist = new double[nb];
        for (int k = 0; k < zs.Count; k++) hist[Math.Clamp((int)Math.Floor((zs[k] - (p.Z - reach)) / Band), 0, nb - 1)] += ws[k];
        zs.Sort();
        int best = -1;
        double bestScore = 0;
        for (int b = 0; b < nb; b++)
        {
            if (hist[b] == 0) continue;
            double d = -reach + (b + 0.5) * Band;
            double score = prior > 0 ? hist[b] * Math.Exp(-0.5 * d * d / (prior * prior)) : hist[b];
            if (score > bestScore) { bestScore = score; best = b; } // ties: the lower band
        }
        double mid = p.Z - reach + (best + 0.5) * Band;
        var near = new List<double>();
        foreach (double z in zs) if (Math.Abs(z - mid) <= 0.03) near.Add(z);
        if (near.Count < minCells) return null;
        return near[near.Count / 2];
    }

    public Vec3? NormalAt(int s)
    {
        if (_nrmCache.TryGetValue(s, out var hit) && Frames - hit.Frame < (Fine ? 30 : 90)) return hit.Normal;
        Vec3 q = Position(s);
        if (Fine)
        {
            PlaneFit r = MomentNormal(q.X, q.Y, q.Z);
            _nrmCache[s] = r;
            return r.Normal;
        }
        var c = CoarseIjk(q);
        var pts = new List<Vec3>();
        for (long dk = -1; dk <= 1; dk++)
            for (long dj = -1; dj <= 1; dj++)
                for (long di = -1; di <= 1; di++)
                {
                    if (!_coarse.TryGetValue(CoarseKey(c.I + di, c.J + dj, c.K + dk), out var cl)) continue;
                    foreach (int u in cl)
                    {
                        if (_l[u] <= Iso) continue;
                        Vec3 t = Position(u);
                        if ((t.X - q.X) * (t.X - q.X) + (t.Y - q.Y) * (t.Y - q.Y) + (t.Z - q.Z) * (t.Z - q.Z) < 0.04) pts.Add(t);
                    }
                }
        Vec3? n = null, mean = null;
        double plan = 0, sd = 0;
        if (pts.Count >= 5)
        {
            double mx = 0, my = 0, mz = 0;
            foreach (Vec3 p in pts) { mx += p.X; my += p.Y; mz += p.Z; }
            mx /= pts.Count; my /= pts.Count; mz /= pts.Count;
            mean = new Vec3(mx, my, mz);
            Span<double> cm = stackalloc double[9];
            Span<double> d = stackalloc double[3];
            foreach (Vec3 p in pts)
            {
                d[0] = p.X - mx; d[1] = p.Y - my; d[2] = p.Z - mz;
                for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) cm[a * 3 + b] += d[a] * d[b];
            }
            var (val, vec) = LinearAlgebra.Eig3(cm);
            plan = val[1] > 1e-6 ? MathUtil.Clamp(1 - val[0] / val[1], 0, 1) : 0;
            if (val[0] < 0.15 * val[1] && val[1] > 1e-5) n = vec[0];
            sd = Math.Sqrt(Math.Max(0, val[0]) / pts.Count);
        }
        _nrmCache[s] = new PlaneFit { Frame = Frames, Normal = n, Planarity = plan, Mean = mean, Neighbours = pts.Count, Sigma = sd };
        return n;
    }

    // ---- building ----

    /// <summary>Lowers the log-odds of cells the ray o -> p passes through (3D DDA), stopping short of the hit.
    /// Rays grazing a surface, or clipping only the corner of a cell away from its point, do not count.
    /// Reference: <c>carve(o, p)</c>.</summary>
    private void Carve(Vec3 o, Vec3 p)
    {
        double r = Resolution;
        Vec3 dv = p - o;
        double dist = dv.Length;
        if (dist < 1e-6) return;
        Vec3 dir = dv * (1 / dist);
        if (!Vox(o, out int vi, out int vj, out int vk)) return;
        Span<int> v = stackalloc int[] { vi, vj, vk };
        Span<double> dd = stackalloc double[] { dir.X, dir.Y, dir.Z };
        Span<double> oo = stackalloc double[] { o.X, o.Y, o.Z };
        Span<double> org = stackalloc double[] { _ox, _oy, _oz };
        Span<int> step = stackalloc int[3];
        Span<double> tDelta = stackalloc double[3], tMax = stackalloc double[3];
        Span<int> dims = stackalloc int[] { _nx, _ny, _nz };
        for (int a = 0; a < 3; a++)
        {
            step[a] = dd[a] > 0 ? 1 : -1;
            tDelta[a] = Math.Abs(dd[a]) < 1e-12 ? 1e9 : r / Math.Abs(dd[a]);
            if (Math.Abs(dd[a]) < 1e-12) tMax[a] = 1e9;
            else
            {
                double b = org[a] + (v[a] + (dd[a] > 0 ? 1 : 0)) * r;
                tMax[a] = (b - oo[a]) / dd[a];
            }
        }
        double tEnd = dist - Math.Max(r * 1.2, 0.03 + 0.012 * dist * 2);
        double nMax = Math.Ceiling(dist / r * 1.8) + 10;
        for (int n = 0; n < nMax; n++)
        {
            int a = tMax[0] < tMax[1] ? (tMax[0] < tMax[2] ? 0 : 2) : (tMax[1] < tMax[2] ? 1 : 2);
            if (tMax[a] > tEnd) break;
            v[a] += step[a]; tMax[a] += tDelta[a];
            if (v[a] < 0 || v[a] >= dims[a]) break;
            if (!_map.TryGetValue(Id(v[0], v[1], v[2]), out int s)) continue;
            double old = _l[s];
            if (old <= LogMin) continue;
            double k = 1;
            if (old > Iso)
            {
                if (NormalAt(s) is Vec3 nn)
                {
                    double c = Math.Abs(nn.X * dir.X + nn.Y * dir.Y + nn.Z * dir.Z);
                    if (c < 0.35) continue;
                    k = Math.Min(1, c * 1.4);
                }
                Vec3 q = Position(s);
                double w0 = q.X - o.X, w1 = q.Y - o.Y, w2 = q.Z - o.Z, tt = w0 * dir.X + w1 * dir.Y + w2 * dir.Z;
                double dperp = MathUtil.Hypot(w0 - tt * dir.X, w1 - tt * dir.Y, w2 - tt * dir.Z);
                if (dperp > Math.Max(r * 0.45, 0.012)) continue;
            }
            double nw = Math.Max(LogMin, old - LogMiss * k);
            _l[s] = (float)nw;
            if (_miss[s] < 65535) _miss[s]++;
            if (old > Iso && nw <= Iso) { Touch(s); Version++; MomentSync(s); }
        }
    }

    /// <summary>Unit direction of a ray at azimuth / elevation off the sensor axis, in the world.</summary>
    private static Vec3 RayDirection(Mat3 r, double cd, double sd, double az, double el)
    {
        Vec3 d0 = new Vec3(1, -Math.Tan(az), Math.Tan(el)).Normalized();
        return r * new Vec3(d0.X * cd + d0.Z * sd, d0.Y, -d0.X * sd + d0.Z * cd);
    }

    /// <summary>The closest-target point of every valid zone of a frame placed at <paramref name="position"/>,
    /// <paramref name="attitude"/>, with its range. Reference: <c>framePoints(frame)</c>.</summary>
    /// <summary>Every zone's ray: direction and range, NaN where the zone returned nothing. Not in the reference.</summary>
    public static List<(Vec3 Direction, double Range)> FrameRays(TofPacket f, Quat attitude)
    {
        int nZ = f.Zones;
        double zw = f.FieldOfView / nZ, half = (nZ - 1) / 2.0;
        Mat3 rot = Mat3.FromQuat(attitude);
        double cd = Math.Cos(f.Depression), sd = Math.Sin(f.Depression);
        var list = new List<(Vec3, double)>(nZ * nZ);
        for (int i = 0; i < nZ; i++)
            for (int j = 0; j < nZ; j++)
            {
                int k = i * nZ + j;
                list.Add((RayDirection(rot, cd, sd, (j - half) * zw, (half - i) * zw), f.Valid[k] == 0 ? double.NaN : f.Ranges[k]));
            }
        return list;
    }

    public static List<(Vec3 Point, double Range)> FramePoints(TofPacket f, Vec3 position, Quat attitude)
    {
        int nZ = f.Zones;
        double zw = f.FieldOfView / nZ, half = (nZ - 1) / 2.0;
        Mat3 rot = Mat3.FromQuat(attitude);
        double cd = Math.Cos(f.Depression), sd = Math.Sin(f.Depression);
        Vec3 o = position + rot * f.MountPosition;
        var list = new List<(Vec3, double)>(nZ * nZ);
        for (int i = 0; i < nZ; i++)
            for (int j = 0; j < nZ; j++)
            {
                int k = i * nZ + j;
                if (f.Valid[k] == 0) continue;
                Vec3 d = RayDirection(rot, cd, sd, (j - half) * zw, (half - i) * zw);
                list.Add((o + d * (double)f.Ranges[k], f.Ranges[k]));
            }
        return list;
    }

    /// <summary>Adds one dToF frame placed at <paramref name="position"/>, <paramref name="attitude"/> (the pose the
    /// robot sent, or the scan matcher's correction of it). Reference: <c>insert(frame)</c>.</summary>
    public void Insert(TofPacket f, Vec3 position, Quat attitude)
    {
        int nZ = f.Zones, mt = TofPacket.MaxTargets;
        double zw = f.FieldOfView / nZ;
        Mat3 rot = Mat3.FromQuat(attitude);
        double cd = Math.Cos(f.Depression), sd = Math.Sin(f.Depression);
        Vec3 o = position + rot * f.MountPosition;
        Frames++;
        Trail.Add(position);
        int zones = nZ * nZ;
        var pts = new Vec3[zones];
        var has = new bool[zones];
        var dirs = new Vec3[zones];
        var sl = new int[zones];
        Array.Fill(sl, -1);
        double half = (nZ - 1) / 2.0;
        for (int i = 0; i < nZ; i++)
            for (int j = 0; j < nZ; j++)
            {
                int k = i * nZ + j;
                if (f.Valid[k] == 0) continue; // no return: a dark surface or nothing; do not carve
                double az = (j - half) * zw, el = (half - i) * zw;
                Vec3 d = RayDirection(rot, cd, sd, az, el);
                double r0 = f.Ranges[k];
                Vec3 p = o + d * r0;
                pts[k] = p; has[k] = true; dirs[k] = d;
                if (ConeCarving)
                {
                    // the closest return means the whole cone is empty up to it: carve the cone, not just the axis
                    for (int a = -1; a <= 1; a++)
                        for (int b = -1; b <= 1; b++)
                        {
                            Vec3 dd = (a != 0 || b != 0) ? RayDirection(rot, cd, sd, az + b * zw * 0.4, el + a * zw * 0.4) : d;
                            Carve(o, o + dd * r0);
                        }
                }
                else Carve(o, p);
            }

        // zones with no return where the floor should be: water, black rubber or a hole. Remember where.
        FloorZ = FloorZ is double fz0 ? Math.Min(fz0 + 0.002, position.Z - 0.11) : position.Z - 0.11;
        double floorZ = FloorZ.Value;
        for (int i = 0; i < nZ; i++)
            for (int j = 0; j < nZ; j++)
            {
                int k = i * nZ + j;
                if (f.Valid[k] != 0) continue;
                Vec3 d = RayDirection(rot, cd, sd, (j - half) * zw, (half - i) * zw);
                if (d.Z > -0.05) continue;
                double t = (floorZ - o.Z) / d.Z;
                if (t <= 0 || t > 1.8) continue;
                double x = o.X + d.X * t, y = o.Y + d.Y * t;
                var key = ((int)Math.Floor((x - _ox) / 0.25), (int)Math.Floor((y - _oy) / 0.25));
                _dark[key] = (_dark.TryGetValue(key, out int c0) ? c0 : 0) + 1;
            }

        for (int k = 0; k < zones; k++)
        {
            if (!has[k]) continue;
            int nt = f.TargetCount[k];
            for (int t = 0; t < nt; t++)
            {
                int ti = k * mt + t;
                double rg = f.TargetDistance[ti];
                Vec3 p = t == 0 ? pts[k] : o + dirs[k] * rg;
                double foot = rg * zw;
                double sig = f.TargetSigma[ti], xs = Math.Max(0, sig - (0.004 + 0.012 * rg));
                double snr = f.TargetSignal[ti], refl = f.TargetReflectance[ti];
                AddRaw(p, foot, xs, snr, refl, t, nt);
                if (!Vox(p, out int vi, out int vj, out int vk)) continue;
                int s = Slot(vi, vj, vk);
                double old = _l[s];
                _l[s] = (float)Math.Min(LogMax, old + LogHit * (t != 0 ? 0.6 : 1));
                // footprint-weighted mean: a close look (small footprint) outweighs many distant ones
                double w = (t != 0 ? 0.5 : 1) / (foot * foot);
                _s[s * 3] = (float)(_s[s * 3] + w * p.X);
                _s[s * 3 + 1] = (float)(_s[s * 3 + 1] + w * p.Y);
                _s[s * 3 + 2] = (float)(_s[s * 3 + 2] + w * p.Z);
                _w[s] = (float)(_w[s] + w);
                if (_cnt[s] < 65535) _cnt[s]++;
                int c = _cnt[s];
                // spinning smears the zone across the scene: that range spread is motion, not texture
                if (!(f.GyroRate > 1.2))
                {
                    unchecked { _nx2[s]++; }
                    _xsig[s] = (float)(_xsig[s] + (xs - _xsig[s]) / _nx2[s]);
                }
                _snr[s] = (float)(_snr[s] + (snr - _snr[s]) / c);
                _refl[s] = (float)(_refl[s] + (refl - _refl[s]) / c);
                if (nt > 1 && _multi[s] < 65535) _multi[s]++;
                _foot[s] = (float)Math.Min(_foot[s], foot);
                if (old <= Iso) Version++;
                Touch(s);
                Hits++;
                _lf[s] = Frames;
                MomentSync(s);
                if (t == 0) sl[k] = s;
            }
        }

        // triangles between neighbouring zones that look at one continuous surface
        void Tri(int ka, int kb, int kc)
        {
            int a = sl[ka], b = sl[kb], c = sl[kc];
            if (a < 0 || b < 0 || c < 0 || a == b || b == c || a == c) return;
            Vec3 pa = pts[ka], pb = pts[kb], pc = pts[kc];
            double rr = Math.Max(Math.Max((double)f.Ranges[ka], f.Ranges[kb]), f.Ranges[kc]);
            if (rr > TriangleRange) return;
            double maxE = rr * zw * 1.6 + 2 * Resolution + 0.03; // ~ neighbour spacing, with slack for slopes
            if ((pa - pb).Length > maxE || (pb - pc).Length > maxE || (pa - pc).Length > maxE) return;
            Vec3 nn = Vec3.Cross(pb - pa, pc - pa);
            double nl = nn.Length;
            if (nl < 1e-9) return;
            double view = Math.Abs(Vec3.Dot(nn * (1 / nl), dirs[ka]));
            if (view < 0.2) return; // grazing: a depth jump, not a surface
            int s0 = Math.Min(a, Math.Min(b, c)), s2 = Math.Max(a, Math.Max(b, c)), s1 = a + b + c - s0 - s2;
            if (!_tris.Add((s0, s1, s2))) return;
            long vid = _vid[s0];
            int vi = (int)(vid % _nx), vj = (int)(vid / _nx % _ny), vk = (int)(vid / ((long)_nx * _ny));
            int ch = ChunkOf(vi, vj, vk);
            if (!_chunkTris.TryGetValue(ch, out var lst)) { _chunkTris[ch] = lst = new List<(int, int, int)>(); _chunkOrder.Add(ch); }
            lst.Add((s0, s1, s2));
            foreach (int s in new[] { s0, s1, s2 }) if (!_tc[s].Contains(ch)) _tc[s].Add(ch);
            _dirty.Add(ch);
        }
        for (int i = 0; i + 1 < nZ; i++)
            for (int j = 0; j + 1 < nZ; j++)
            {
                int k00 = i * nZ + j, k01 = k00 + 1, k10 = k00 + nZ, k11 = k10 + 1;
                // split along the shorter diagonal
                bool ok = has[k00] && has[k11] && has[k01] && has[k10];
                if (ok && (pts[k01] - pts[k10]).Length < (pts[k00] - pts[k11]).Length) { Tri(k00, k01, k10); Tri(k01, k11, k10); }
                else { Tri(k00, k01, k11); Tri(k00, k11, k10); }
            }
    }

    /// <summary>The shown triangles of a chunk; where several cover the same bit of surface (6 cm, same coarse
    /// orientation), the most confident wins. Reference: <c>meshChunk(ci)</c>.</summary>
    public ChunkMesh MeshChunk(int chunk)
    {
        if (!_chunkTris.TryGetValue(chunk, out var lst)) return new ChunkMesh(Array.Empty<float>(), Array.Empty<int>());
        MapRefinement? r = Refine;
        bool priority = r is not null && r.Priority;
        var cand = new List<((int A, int B, int C) T, Vec3 P0, Vec3 P1, Vec3 P2, double C)>();
        foreach (var t in lst)
        {
            if (!Show(t.A) || !Show(t.B) || !Show(t.C)) continue;
            Vec3 p0 = DisplayPosition(t.A), p1 = DisplayPosition(t.B), p2 = DisplayPosition(t.C);
            double c = priority ? (Confidence(t.A) + Confidence(t.B) + Confidence(t.C)) / 3 : 0;
            cand.Add((t, p0, p1, p2, c));
        }
        var keep = cand;
        if (priority && cand.Count > 1)
        {
            var index = new Dictionary<(long, long, long, int, int, int), int>();
            keep = new List<((int, int, int), Vec3, Vec3, Vec3, double)>();
            foreach (var k in cand)
            {
                double cx = (k.P0.X + k.P1.X + k.P2.X) / 3, cy = (k.P0.Y + k.P1.Y + k.P2.Y) / 3, cz = (k.P0.Z + k.P1.Z + k.P2.Z) / 3;
                double ux = k.P1.X - k.P0.X, uy = k.P1.Y - k.P0.Y, uz = k.P1.Z - k.P0.Z, vx = k.P2.X - k.P0.X, vy = k.P2.Y - k.P0.Y, vz = k.P2.Z - k.P0.Z;
                double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                double nl = MathUtil.Hypot(nx, ny, nz);
                if (nl == 0 || double.IsNaN(nl)) nl = 1;
                nx /= nl; ny /= nl; nz /= nl;
                if (nz < 0 || (nz == 0 && ny < 0)) { nx = -nx; ny = -ny; nz = -nz; }
                // bucket by position (6 cm) and coarse orientation so a floor and the wall above it don't compete
                var key = ((long)Math.Floor(cx / 0.06), (long)Math.Floor(cy / 0.06), (long)Math.Floor(cz / 0.06),
                    (int)MathUtil.JsRound(nx * 2), (int)MathUtil.JsRound(ny * 2), (int)MathUtil.JsRound(nz * 2));
                if (!index.TryGetValue(key, out int at)) { index[key] = keep.Count; keep.Add(k); }
                else if (k.C > keep[at].Item5) keep[at] = k;
            }
        }
        var pos = new float[keep.Count * 9];
        var slots = new int[keep.Count * 3];
        for (int i = 0; i < keep.Count; i++)
        {
            var k = keep[i];
            Vec3[] ps = { k.Item2, k.Item3, k.Item4 };
            for (int c = 0; c < 3; c++)
            {
                pos[i * 9 + c * 3] = (float)ps[c].X; pos[i * 9 + c * 3 + 1] = (float)ps[c].Y; pos[i * 9 + c * 3 + 2] = (float)ps[c].Z;
            }
            slots[i * 3] = k.Item1.Item1; slots[i * 3 + 1] = k.Item1.Item2; slots[i * 3 + 2] = k.Item1.Item3;
        }
        return new ChunkMesh(pos, slots);
    }

    /// <summary>The shown cells as points at their display positions. Reference: <c>pointCloud()</c>.</summary>
    public PointCloud BuildPointCloud()
    {
        var pos = new List<float>(Count * 3);
        var slots = new List<int>(Count);
        for (int s = 0; s < Count; s++)
        {
            if (!Show(s)) continue;
            Vec3 p = DisplayPosition(s, single: true);
            pos.Add((float)p.X); pos.Add((float)p.Y); pos.Add((float)p.Z);
            slots.Add(s);
        }
        return new PointCloud(pos.ToArray(), slots.ToArray(), slots.Count);
    }
}
