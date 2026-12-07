using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Base.Mapping;

/// <summary>A received frame and the pose the base station places it with (plus a per-frame height fix).</summary>
public readonly record struct PlacedFrame(TofPacket Packet, Vec3 Position, Quat Attitude, double Dz = 0);

/// <summary>A 4-DOF correction x' = Rz(<see cref="Theta"/>) x + <see cref="T"/> of raw odometry. A class: the frames
/// of one batch share one instance, and loop closure updates each shared instance once.</summary>
public sealed class MapTransform
{
    public MapTransform(Vec3 t, double theta) { T = t; Theta = theta; }
    public Vec3 T { get; }
    public double Theta { get; }
}

/// <summary>Result of registering points to a map. Reference: the object <c>solve</c> returns.</summary>
public sealed class MatchResult
{
    public int Points { get; init; }
    public int Used { get; set; }
    public double Rms { get; set; }
    public bool Ok { get; set; }
    public bool Rejected { get; set; }
    public Vec3 Dt { get; set; }
    public double Dth { get; set; }
    public Vec3 Centroid { get; set; }
    /// <summary>Smallest eigenvalue of the x, y, yaw information.</summary>
    public double Information { get; set; }
    /// <summary>Loop closures: the keyframe matched.</summary>
    public int Keyframe { get; set; } = -1;
}

/// <summary>
/// Scan matching at the base station. Frames are corrected by a 4-DOF offset (x, y, z, yaw: roll and pitch are fine
/// thanks to gravity), buffered into short batches and each batch is registered to the map built so far
/// (point-to-plane ICP, Huber weights, degeneracy-aware). Keyframes along the path allow loop closure: back near a
/// place passed long ago, the recent frames are registered to the old stretch and the correction is spread along the
/// path, then the map is rebuilt. Port of <c>Matcher</c> in reference/core.js.
/// </summary>
public sealed class Matcher
{
    public sealed record LogEntry(TofPacket Frame, double S, double Dz)
    {
        public required MapTransform T { get; set; }
    }

    public sealed record Keyframe(int I, double S)
    {
        public required Vec3 C { get; set; }
    }

    private readonly BaseStationParams _p;
    private readonly MapBounds _bounds;
    private MatchResult? _pendingLoop;
    private Vec3? _lastPos;
    private double _coolS = -1e9;

    public Matcher(BaseStationParams p, MapBounds bounds)
    {
        _p = p;
        _bounds = bounds;
        if (p.PoseGraph) Graph = new PoseGraph();
    }

    // ---- pose graph (not in the reference, docs/LOCALIZATION.md) ----

    /// <summary>One node per recorded batch: the robot pose of its last frame. Null unless
    /// <see cref="BaseStationParams.PoseGraph"/>.</summary>
    public PoseGraph? Graph { get; private set; }
    private readonly List<(int First, int Count, Vec3 RawP, double RawYaw)> _nodes = new();
    private bool _newSegment;
    private int _lastSeqEdge = -1;
    private MapTransform? _preSpin;
    public int GraphSolves { get; private set; }
    public int LastNode => _nodes.Count - 1;
    public (int First, int Count) NodeFrames(int node) => (_nodes[node].First, _nodes[node].Count);

    private static readonly PoseSigma StartSigma = new(0.001, 0.001, 0.0002);
    private static readonly PoseSigma RestartSigma = new(0.05, 0.05, 1 * MathUtil.Deg);
    private static readonly PoseSigma LoopSigma = new(0.02, 0.02, 0.3 * MathUtil.Deg);

    /// <summary>Odometry between two batches: a few millimetres, plus drift with the distance hopped and the angle
    /// turned (gyro scale error).</summary>
    private static PoseSigma OdometrySigma(double distance, double turn) =>
        new(0.004 + 0.03 * distance, 0.004 + 0.02 * distance, 0.1 * MathUtil.Deg + 0.5 * MathUtil.Deg * distance + 0.01 * turn);

    private void AddGraphNode(int first, int count, MapTransform tr)
    {
        var (rp, rq) = Raw(Log[first + count - 1].Frame);
        double ryaw = rq.Yaw, c = Math.Cos(tr.Theta), s = Math.Sin(tr.Theta);
        var pose = new Pose4(new Vec3(c * rp.X - s * rp.Y + tr.T.X, s * rp.X + c * rp.Y + tr.T.Y, rp.Z + tr.T.Z), Pose4.Wrap(ryaw + tr.Theta));
        int n = Graph!.AddNode(pose);
        _nodes.Add((first, count, rp, ryaw));
        _lastSeqEdge = -1;
        if (n == 0) Graph.AddPrior(n, pose, StartSigma);
        else if (_newSegment) Graph.AddPrior(n, pose, RestartSigma); // odometry restarted: no edge to before
        else
        {
            var prev = _nodes[n - 1];
            double d = MathUtil.Hypot(rp.X - prev.RawP.X, rp.Y - prev.RawP.Y), turn = Math.Abs(Pose4.Wrap(ryaw - prev.RawYaw));
            _lastSeqEdge = Graph.AddRelative(n - 1, n, Pose4.Between(Graph[n - 1], pose), OdometrySigma(d, turn));
        }
        _newSegment = false;
    }

    /// <summary>The correction when a spin began (before any of its frames moved it).</summary>
    internal void BeginSpin(MapCorrection before) => _preSpin = new MapTransform(before.Translation, before.Theta);

    /// <summary>
    /// The last batch is a spin registered to the anchors: hold its pose there. Its odometry edge is set back to the
    /// pose before that registration, so the jump the anchors made is new evidence that the solve spreads back along
    /// the path, not something the odometry already agreed with.
    /// </summary>
    internal void AnchorLast(PoseSigma s)
    {
        int n = LastNode;
        if (_lastSeqEdge >= 0 && _preSpin is MapTransform pre)
        {
            var (_, _, rp, ryaw) = _nodes[n];
            double c = Math.Cos(pre.Theta), sn = Math.Sin(pre.Theta);
            var before = new Pose4(new Vec3(c * rp.X - sn * rp.Y + pre.T.X, sn * rp.X + c * rp.Y + pre.T.Y, rp.Z + pre.T.Z), Pose4.Wrap(ryaw + pre.Theta));
            Graph!.SetRelative(_lastSeqEdge, Pose4.Between(Graph[n - 1], before));
        }
        Graph!.AddPrior(n, Graph[n], s);
    }

    /// <summary>A loop closure as a graph edge: the last node, moved by the loop fit, seen from the keyframe's node.</summary>
    internal void AddLoopEdge(MatchResult res)
    {
        int n = LastNode, li = Keys[res.Keyframe].I, k = 0;
        while (k + 1 < _nodes.Count && _nodes[k + 1].First <= li) k++;
        Pose4 x = Graph![n];
        Vec3 cen = res.Centroid;
        double c = Math.Cos(res.Dth), s = Math.Sin(res.Dth);
        var moved = new Pose4(new Vec3(cen.X + c * (x.P.X - cen.X) - s * (x.P.Y - cen.Y) + res.Dt.X,
            cen.Y + s * (x.P.X - cen.X) + c * (x.P.Y - cen.Y) + res.Dt.Y, x.P.Z + res.Dt.Z), Pose4.Wrap(x.Yaw + res.Dth));
        Graph.AddRelative(k, n, Pose4.Between(Graph[k], moved), LoopSigma);
        Loops++;
        _coolS = Path + 1.5;
    }

    /// <summary>Solves the graph and moves every logged frame, keyframe and the current correction with its node.</summary>
    internal void OptimizeGraph()
    {
        Graph!.Optimize();
        GraphSolves++;
        for (int i = 0; i < _nodes.Count; i++)
        {
            var (first, count, rp, ryaw) = _nodes[i];
            Pose4 x = Graph[i];
            double th = Pose4.Wrap(x.Yaw - ryaw), c = Math.Cos(th), s = Math.Sin(th);
            var tr = new MapTransform(new Vec3(x.P.X - (c * rp.X - s * rp.Y), x.P.Y - (s * rp.X + c * rp.Y), x.P.Z - rp.Z), th);
            for (int k = first; k < first + count; k++) Log[k].T = tr;
            if (i == _nodes.Count - 1) { T = tr.T; Theta = tr.Theta; }
        }
        foreach (Keyframe k in Keys) k.C = Place(Log[k.I]).Position;
        if (Log.Count > 0) _lastPos = Apply(Log[^1].T.T, Log[^1].T.Theta, Log[^1].Frame).Position;
    }

    /// <summary>Current correction of raw odometry (the robot is sent this).</summary>
    public Vec3 T { get; private set; }
    public double Theta { get; private set; }
    public MapCorrection Correction => new(T, Theta);

    internal List<PlacedFrame> Batch { get; } = new();
    internal List<TofPacket> RawBatch { get; } = new();
    public int? ResetCount { get; internal set; }

    public int Runs { get; private set; }
    public int Accepted { get; private set; }
    public int Loops { get; private set; }
    public int LoopTries { get; private set; }
    /// <summary>Path [m] where the robot was last near an old keyframe far back along the path (a loop candidate).</summary>
    public double? LoopCandidatePath { get; private set; }
    public double Path { get; private set; }
    public MatchResult? Last { get; private set; }
    public MatchResult? LastLoopTry { get; private set; }
    public List<LogEntry> Log { get; } = new();
    public List<Keyframe> Keys { get; } = new();

    /// <summary>Starts over (new map). Like the reference's <c>reset()</c> this keeps the last position, a pending
    /// loop fit and the reset count.</summary>
    public void Reset()
    {
        T = Vec3.Zero; Theta = 0; Batch.Clear(); RawBatch.Clear(); Runs = 0; Accepted = 0; Last = null;
        Log.Clear(); Keys.Clear(); Path = 0; Loops = 0; LoopTries = 0; LoopCandidatePath = null; _coolS = -1e9;
        if (Graph is not null) { Graph = new PoseGraph(); _nodes.Clear(); }
    }

    /// <summary>The robot was reset: its odometry restarted at the true pose; the map stays.</summary>
    public void Restart()
    {
        T = Vec3.Zero; Theta = 0; Batch.Clear(); RawBatch.Clear(); _lastPos = null;
        _newSegment = true;
    }

    /// <summary>A frame's pose in raw odometry: undoes the correction the robot had already applied.</summary>
    public static (Vec3 P, Quat Q) Raw(TofPacket f) => Raw(f.EstimatedPosition, f.EstimatedAttitude, f.AppliedCorrection);

    /// <summary>A pose estimate in raw odometry: undoes the correction <paramref name="applied"/> already in it.</summary>
    public static (Vec3 P, Quat Q) Raw(Vec3 estimatedPosition, Quat estimatedAttitude, MapCorrection? applied)
    {
        if (applied is not MapCorrection a || a.IsZero) return (estimatedPosition, estimatedAttitude);
        double c = Math.Cos(-a.Theta), s = Math.Sin(-a.Theta);
        Vec3 d = estimatedPosition - a.Translation;
        return (new Vec3(c * d.X - s * d.Y, s * d.X + c * d.Y, d.Z), Quat.FromAxisAngle(Vec3.UnitZ, -a.Theta) * estimatedAttitude);
    }

    /// <summary>A pose estimate placed with correction <paramref name="t"/>, <paramref name="theta"/>.</summary>
    public static (Vec3 P, Quat Q) Apply(Vec3 t, double theta, Vec3 estimatedPosition, Quat estimatedAttitude, MapCorrection? applied)
    {
        var (p, q) = Raw(estimatedPosition, estimatedAttitude, applied);
        double c = Math.Cos(theta), s = Math.Sin(theta);
        return (new Vec3(c * p.X - s * p.Y + t.X, s * p.X + c * p.Y + t.Y, p.Z + t.Z), Quat.FromAxisAngle(Vec3.UnitZ, theta) * q);
    }

    /// <summary>The frame placed with correction <paramref name="t"/>, <paramref name="theta"/>.</summary>
    public static PlacedFrame Apply(Vec3 t, double theta, TofPacket f)
    {
        var (p, q) = Apply(t, theta, f.EstimatedPosition, f.EstimatedAttitude, f.AppliedCorrection);
        return new PlacedFrame(f, p, q);
    }

    /// <summary>A logged frame at its current placement (transform plus its height fix).</summary>
    public static PlacedFrame Place(LogEntry e)
    {
        PlacedFrame g = Apply(e.T.T, e.T.Theta, e.Frame);
        return e.Dz != 0 ? g with { Position = new Vec3(g.Position.X, g.Position.Y, g.Position.Z + e.Dz) } : g;
    }

    public PlacedFrame Correct(TofPacket f) => Apply(T, Theta, f);

    /// <summary>A camera still's pose with the current correction.</summary>
    public (Vec3 P, Quat Q) Correct(CameraPacket c) => Apply(T, Theta, c.EstimatedPosition, c.EstimatedAttitude, c.AppliedCorrection);
    public (Vec3 P, Quat Q) Correct(LaserPacket l) => Apply(T, Theta, l.EstimatedPosition, l.EstimatedAttitude, l.AppliedCorrection);
    public (Vec3 P, Quat Q) Correct(LidarPacket l) => Apply(T, Theta, l.EstimatedPosition, l.EstimatedAttitude, l.AppliedCorrection);

    /// <summary>Moves the correction up by <paramref name="dz"/> (the stance floor fix). Not in the reference.</summary>
    internal void ShiftZ(double dz) => T = new Vec3(T.X, T.Y, T.Z + dz);

    /// <summary>Records the batch as inserted (with the final transform) and maintains keyframes.</summary>
    internal void Record(List<TofPacket> frames, List<PlacedFrame>? placed)
    {
        var tr = new MapTransform(T, Theta);
        for (int i = 0; i < frames.Count; i++)
        {
            TofPacket f = frames[i];
            double dz = placed is not null && i < placed.Count ? placed[i].Dz : 0;
            Vec3 p = Apply(tr.T, tr.Theta, f).Position;
            if (_lastPos is Vec3 lp) Path += MathUtil.Hypot(p.X - lp.X, p.Y - lp.Y);
            _lastPos = p;
            Log.Add(new LogEntry(f, Path, dz) { T = tr });
            Keyframe? k = Keys.Count > 0 ? Keys[^1] : null;
            if (k is null || Path - k.S > 0.8 || Log.Count - 1 - k.I > 75) Keys.Add(new Keyframe(Log.Count - 1, Path) { C = p });
        }
        if (Graph is not null && frames.Count > 0) AddGraphNode(Log.Count - frames.Count, frames.Count, tr);
    }

    /// <summary>Looks for an old keyframe near here, far back along the path, and registers the recent frames to
    /// just that stretch. A result only when two fits in a row agree and the closure is beyond the sequential
    /// matcher's reach. Reference: <c>tryLoop</c>.</summary>
    internal MatchResult? TryLoop(List<PlacedFrame> frames)
    {
        if (_lastPos is not Vec3 now || Path - _coolS < 1.5) return null;
        int best = -1;
        double bd = _p.LoopRadius;
        for (int j = 0; j < Keys.Count; j++)
        {
            Keyframe k = Keys[j];
            if (Path - k.S < _p.LoopGap) break;
            double d = MathUtil.Hypot(k.C.X - now.X, k.C.Y - now.Y);
            if (d < bd && Math.Abs(k.C.Z - now.Z) < 0.6) { bd = d; best = j; }
        }
        if (best < 0) return null;
        LoopCandidatePath = Path;
        LoopTries++;
        // a small map of that old stretch only (in its current placement)
        int i0 = Keys[Math.Max(0, best - 2)].I, i1 = best + 3 < Keys.Count ? Keys[best + 3].I : Log.Count;
        var old = new Mapper(_bounds, Math.Max(0.05, _p.MapResolution));
        for (int i = i0; i < i1 && Path - Log[i].S >= _p.LoopGap * 0.6; i++)
        {
            PlacedFrame g = Place(Log[i]);
            old.Insert(g.Packet, g.Position, g.Attitude);
        }
        // the last ~1.2 s of frames (more points than one batch)
        var recent = Log.Skip(Math.Max(0, Log.Count - 12)).Select(Place).Concat(frames).ToList();
        MatchResult res = Solve(old, recent, new[] { 0.6, 0.45, 0.34, 0.26, 0.19, 0.14, 0.1, 0.08, 0.07 }, 0.8, 12 * MathUtil.Deg, 1, 80, 0.035, -1);
        res.Keyframe = best;
        LastLoopTry = res;
        if (!res.Ok) return null;
        MatchResult? pd = _pendingLoop;
        if (pd is not null && (pd.Dt - res.Dt).Length < 0.04 && Math.Abs(pd.Dth - res.Dth) < 0.7 * MathUtil.Deg)
        {
            _pendingLoop = null;
            res.Dt = new Vec3((res.Dt.X + pd.Dt.X) / 2, (res.Dt.Y + pd.Dt.Y) / 2, (res.Dt.Z + pd.Dt.Z) / 2);
            res.Dth = (res.Dth + pd.Dth) / 2;
            // height is already pinned per frame to the floor: a loop closure only moves x, y and yaw
            if (_p.FrameZ) res.Dt = new Vec3(res.Dt.X, res.Dt.Y, 0);
            if (res.Dt.Length < _p.LoopMinTranslation && Math.Abs(res.Dth) < _p.LoopMinRotation) return null;
            return res;
        }
        _pendingLoop = res;
        return null;
    }

    /// <summary>Spreads a loop correction along the path since its keyframe (more for later frames) and rebuilds the
    /// map from every received frame. Reference: <c>closeLoop</c>.</summary>
    internal Mapper CloseLoop(MatchResult res)
    {
        double sj = Keys[res.Keyframe].S, span = Math.Max(0.5, Path - sj);
        Vec3 cen = res.Centroid;
        Vec3 D(double a, Vec3 p)
        {
            double c = Math.Cos(a * res.Dth), sn = Math.Sin(a * res.Dth), dx = p.X - cen.X, dy = p.Y - cen.Y;
            return new Vec3(cen.X + c * dx - sn * dy + a * res.Dt.X, cen.Y + sn * dx + c * dy + a * res.Dt.Y, p.Z + a * res.Dt.Z);
        }
        double Frac(double sv) => MathUtil.Clamp((sv - sj) / span, 0, 1);
        var seen = new Dictionary<MapTransform, MapTransform>(ReferenceEqualityComparer.Instance);
        foreach (LogEntry e in Log)
        {
            double a = Frac(e.S);
            if (a <= 0) continue;
            if (!seen.TryGetValue(e.T, out var nt)) { nt = new MapTransform(D(a, e.T.T), e.T.Theta + a * res.Dth); seen[e.T] = nt; }
            e.T = nt;
        }
        foreach (Keyframe k in Keys)
        {
            double a = Frac(k.S);
            if (a > 0) k.C = D(a, k.C);
        }
        T = D(1, T); Theta += res.Dth;
        if (_lastPos is Vec3 lp) _lastPos = D(1, lp);
        Loops++;
        _coolS = Path + 1.5;
        var m = new Mapper(_bounds, _p.MapResolution, _p.ConeCarving);
        foreach (LogEntry e in Log)
        {
            PlacedFrame g = Place(e);
            m.Insert(g.Packet, g.Position, g.Attitude);
        }
        return m;
    }

    /// <summary>ICP of frames against a map: degeneracy-aware 4-DOF point-to-plane (x, y, z, yaw about the
    /// centroid). Reference: <c>solve(mapper, frames, P, o)</c>.</summary>
    internal MatchResult Solve(Mapper mapper, List<PlacedFrame> frames, double[] radii, double maxT, double maxTh, double gain, int minUsed, double maxRms, int minFrame)
    {
        var pts = new List<Vec3>();
        foreach (PlacedFrame f in frames)
            foreach (var (pt, r) in Mapper.FramePoints(f.Packet, f.Position, f.Attitude))
                if (r < 3.0) pts.Add(pt);
        var res = new MatchResult { Points = pts.Count };
        if (pts.Count < 40 || mapper.Count < 200) return res;
        double cx = 0, cy = 0, cz = 0;
        foreach (Vec3 p in pts) { cx += p.X; cy += p.Y; cz += p.Z; }
        cx /= pts.Count; cy /= pts.Count; cz /= pts.Count;
        var cen = new Vec3(cx, cy, cz);
        var x = new double[4];
        var h = new double[4, 4];
        var b = new double[4];
        var a = new double[4];
        Span<double> h3 = stackalloc double[9];
        int used = 0;
        double rss = 0, cond = 0;
        foreach (double rmax in radii)
        {
            double c = Math.Cos(x[3]), s = Math.Sin(x[3]);
            Array.Clear(h); Array.Clear(b);
            used = 0; rss = 0;
            foreach (Vec3 p0 in pts)
            {
                double dx0 = p0.X - cen.X, dy0 = p0.Y - cen.Y;
                var p = new Vec3(cen.X + c * dx0 - s * dy0 + x[0], cen.Y + s * dx0 + c * dy0 + x[1], p0.Z + x[2]);
                int sl = mapper.Nearest(p, rmax, out Vec3 q, minFrame);
                if (sl < 0) continue;
                if (mapper.NormalAt(sl) is not Vec3 n) continue;
                double r = n.X * (p.X - q.X) + n.Y * (p.Y - q.Y) + n.Z * (p.Z - q.Z);
                double w = Math.Abs(r) < 0.03 ? 1 : 0.03 / Math.Abs(r);
                a[0] = n.X; a[1] = n.Y; a[2] = n.Z; a[3] = n.X * -(p.Y - cen.Y - x[1]) + n.Y * (p.X - cen.X - x[0]);
                for (int i = 0; i < 4; i++)
                {
                    b[i] -= w * a[i] * r;
                    for (int j = 0; j < 4; j++) h[i, j] += w * a[i] * a[j];
                }
                used++; rss += r * r;
            }
            if (used < minUsed) { res.Used = used; return res; }
            // degeneracy-aware: only move along directions the geometry pins down
            // (floor only -> z; a wall adds its normal; two walls or a post add yaw)
            const double lv = 1.0; // yaw scaled by a 1 m lever so the units compare
            h3[0] = h[0, 0]; h3[1] = h[0, 1]; h3[2] = h[0, 3] / lv; h3[3] = h[1, 0]; h3[4] = h[1, 1]; h3[5] = h[1, 3] / lv;
            h3[6] = h[3, 0] / lv; h3[7] = h[3, 1] / lv; h3[8] = h[3, 3] / (lv * lv);
            var (val, vec) = LinearAlgebra.Eig3(h3);
            double thr = _p.MinInformation;
            const double lam = 4;
            for (int i = 0; i < 4; i++) h[i, i] += lam;
            double[]? dx = LinearAlgebra.Solve(h, b);
            if (dx is null) break;
            double v0 = dx[0], v1 = dx[1], v2 = dx[3] * lv;
            for (int e = 0; e < 3; e++)
            {
                if (!(val[e] < thr)) continue;
                Vec3 u = vec[e];
                double d = u.X * v0 + u.Y * v1 + u.Z * v2;
                v0 -= d * u.X; v1 -= d * u.Y; v2 -= d * u.Z;
            }
            if (h[2, 2] - lam < thr) dx[2] = 0;
            dx[0] = v0; dx[1] = v1; dx[3] = v2 / lv;
            cond = val[0];
            for (int i = 0; i < 4; i++) x[i] += dx[i];
        }
        res.Used = used;
        res.Rms = Math.Sqrt(rss / Math.Max(1, used));
        res.Centroid = cen;
        if (MathUtil.Hypot(x[0], x[1], x[2]) > maxT || Math.Abs(x[3]) > maxTh || res.Rms > maxRms) { res.Rejected = true; return res; }
        for (int i = 0; i < 4; i++) x[i] *= gain;
        res.Ok = true; res.Dt = new Vec3(x[0], x[1], x[2]); res.Dth = x[3]; res.Information = cond;
        return res;
    }

    /// <summary>Per-frame height: the in-flight height estimate wanders by centimetres within one hop, which one
    /// rigid correction per batch cannot follow. Floor-like matches only. Reference: <c>refineZ</c>.</summary>
    internal static PlacedFrame RefineZ(Mapper mapper, PlacedFrame f, int minFrame)
    {
        var rs = new List<double>();
        foreach (var (p, r) in Mapper.FramePoints(f.Packet, f.Position, f.Attitude))
        {
            if (r > 2.5) continue;
            int sl = mapper.Nearest(p, 0.15, out Vec3 q, minFrame);
            if (sl < 0) continue;
            if (mapper.NormalAt(sl) is not Vec3 n || Math.Abs(n.Z) < 0.85) continue;
            rs.Add(((p.X - q.X) * n.X + (p.Y - q.Y) * n.Y + (p.Z - q.Z) * n.Z) / n.Z);
        }
        if (rs.Count < 12) return f;
        rs.Sort();
        double dz = MathUtil.Clamp(-rs[rs.Count >> 1], -0.12, 0.12);
        return f with { Position = new Vec3(f.Position.X, f.Position.Y, f.Position.Z + dz), Dz = dz };
    }

    /// <summary>Sequential registration of a batch to the whole map: on a revisit it snaps to what is already there.
    /// Returns the batch with the refinement applied and updates the correction. Reference: <c>register</c>.</summary>
    internal List<PlacedFrame> Register(Mapper mapper, List<PlacedFrame> frames)
    {
        Runs++;
        MatchResult res = Solve(mapper, frames, new[] { 0.30, 0.24, 0.18, 0.14, 0.11, 0.09, 0.08, 0.07 }, 0.12, 4 * MathUtil.Deg, _p.Gain, 30, 0.05, -1);
        Last = res;
        if (!res.Ok) return frames;
        Accepted++;
        return ApplyResult(res, frames);
    }

    public int SpinRuns { get; private set; }
    public int SpinAccepted { get; private set; }
    public MatchResult? LastSpin { get; private set; }
    /// <summary>Whether the last spin scan moved the pose (registered with enough information).</summary>
    public bool LastSpinApplied { get; private set; }

    /// <summary>
    /// Spin scan: the frames of one spin in place (the robot stood on one spot, so only the gyro's yaw separates
    /// them), placed with the current correction as one rigid 360 degree scan and registered to the map in full (no
    /// partial gain). Where a batch sees one wall, the full turn sees the room and pins x, y and yaw. Applied only when
    /// the scan's information is high in every direction. Not in the reference (docs/LOCALIZATION.md).
    /// </summary>
    internal List<PlacedFrame> RegisterSpin(Mapper mapper, List<TofPacket> frames)
    {
        var placed = frames.ConvertAll(Correct);
        SpinRuns++;
        MatchResult res = Solve(mapper, placed, new[] { 0.40, 0.30, 0.22, 0.16, 0.12, 0.10, 0.08, 0.07, 0.06, 0.06 },
            _p.SpinScanMaxTranslation, _p.SpinScanMaxRotation, 1, 60, 0.05, -1);
        LastSpin = res;
        LastSpinApplied = res.Ok && res.Information >= _p.SpinScanMinInformation;
        if (!LastSpinApplied) return placed;
        SpinAccepted++;
        return ApplyResult(res, placed);
    }

    private List<PlacedFrame> ApplyResult(MatchResult res, List<PlacedFrame> frames)
    {
        Vec3 cen = res.Centroid, dt = res.Dt;
        double c = Math.Cos(res.Dth), s = Math.Sin(res.Dth);
        Vec3 Tf(Vec3 p) => new(cen.X + c * (p.X - cen.X) - s * (p.Y - cen.Y) + dt.X, cen.Y + s * (p.X - cen.X) + c * (p.Y - cen.Y) + dt.Y, p.Z + dt.Z);
        T = Tf(T); Theta += res.Dth;
        Quat dq = Quat.FromAxisAngle(Vec3.UnitZ, res.Dth);
        return frames.Select(f => f with { Position = Tf(f.Position), Attitude = dq * f.Attitude }).ToList();
    }
}
