using System;
using System.Collections.Generic;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Base;

/// <summary>
/// The operator's base station for one robot: everything it knows comes from received packets. dToF frames are
/// corrected with the current scan-matching transform, collected into batches, registered to the map, pinned to the
/// floor frame by frame, checked for loop closure, and inserted. <see cref="Correction"/> is what the radio sends back
/// to the robot. Port of <c>Sim.base_receive</c> in reference/core.js.
/// </summary>
public sealed class BaseStation
{
    private readonly BaseStationParams _p;

    public BaseStation(BaseStationParams p, MapBounds bounds)
    {
        _p = p;
        Bounds = bounds;
        Laser = new LaserMap(p.LaserSpacing);
        Matcher = new Matcher(p, bounds);
        Map = NewMap();
        NewNav();
    }

    public BaseStationParams Params => _p;
    public MapBounds Bounds { get; }
    /// <summary>The map shown to the player (rebuilt on loop closure: watch <see cref="MapGeneration"/>).</summary>
    public Mapper Map { get; private set; }
    /// <summary>Fine display cells (&lt; 3 cm) get a 5 cm companion map for scan matching and navigation.</summary>
    public Mapper? NavMap { get; private set; }
    /// <summary>The map that scan matching, exploration and hop prediction use.</summary>
    public Mapper Nav => NavMap ?? Map;
    public Matcher Matcher { get; }
    /// <summary>Increments whenever <see cref="Map"/> is replaced.</summary>
    public int MapGeneration { get; private set; }

    /// <summary>The last received frame, placed with the correction of the moment.</summary>
    public PlacedFrame? LastFrame { get; private set; }
    public double LastReceiveTime { get; private set; }
    public int FramesReceived { get; private set; }

    /// <summary>The correction for the robot's odometry (zero while scan matching is off).</summary>
    public MapCorrection Correction => _p.ScanMatch ? Matcher.Correction : MapCorrection.Zero;

    /// <summary>Raised after the map was rebuilt by a loop closure.</summary>
    public event Action? MapRebuilt;

    /// <summary>The latest display point cloud (see <see cref="BaseStationParams.DisplayEveryBatches"/>).</summary>
    public PointCloud? DisplayPoints { get; private set; }
    /// <summary>Increments with every display snapshot.</summary>
    public int DisplaySerial { get; private set; }
    private readonly SortedDictionary<int, ChunkMesh> _chunkUpdates = new();
    private bool _clearChunks;
    private int _batchesSinceDisplay;

    /// <summary>Chunk meshes prepared since the last call (sorted by chunk); <paramref name="clearAll"/>: the map was
    /// replaced, drop every chunk drawn so far first.</summary>
    public List<(int Chunk, ChunkMesh Mesh)> TakeChunkUpdates(out bool clearAll)
    {
        clearAll = _clearChunks;
        _clearChunks = false;
        var list = new List<(int, ChunkMesh)>(_chunkUpdates.Count);
        foreach (var kv in _chunkUpdates) list.Add((kv.Key, kv.Value));
        _chunkUpdates.Clear();
        return list;
    }

    private void BatchDone(bool rebuilt)
    {
        if (rebuilt) { _clearChunks = true; _chunkUpdates.Clear(); _batchesSinceDisplay = int.MaxValue - 1; }
        if (_p.DisplayEveryBatches <= 0 || ++_batchesSinceDisplay < _p.DisplayEveryBatches) return;
        _batchesSinceDisplay = 0;
        DisplayPoints = Map.BuildPointCloud();
        int[] dirty = rebuilt ? System.Linq.Enumerable.ToArray(Map.Chunks) : Map.TakeDirtyChunks();
        if (rebuilt) Map.TakeDirtyChunks();
        foreach (int c in dirty) _chunkUpdates[c] = Map.MeshChunk(c);
        DisplaySerial++;
    }

    private Mapper NewMap() => new(Bounds, _p.MapResolution, _p.ConeCarving);

    private void NewNav() => NavMap = _p.MapResolution < 0.029 ? new Mapper(Bounds, 0.05, _p.ConeCarving) : null;

    private void MapInsert(PlacedFrame f)
    {
        Map.Insert(f.Packet, f.Position, f.Attitude);
        NavMap?.Insert(f.Packet, f.Position, f.Attitude);
    }

    /// <summary>Clears the map and the matcher (the operator starts over).</summary>
    public void ResetMap()
    {
        Map = NewMap();
        NewNav();
        Matcher.Reset();
        _spin.Clear(); _spinFix.Clear();
        Anchors = null; AnchorScans = 0; _anchorNodes.Clear(); LastSpinPath = null;
        _laserLog.Clear(); _lidarLog.Clear(); Laser.Clear();
        MapGeneration++;
        _clearChunks = true; _chunkUpdates.Clear(); DisplayPoints = null; DisplaySerial++;
    }

    /// <summary>A packet arrived over the radio at <paramref name="time"/>.</summary>
    public void Receive(Packet packet, double time)
    {
        if (packet is TofPacket f)
        {
            if (_p.DetectMotion) DetectMotion(f, time);
            ReceiveTof(f, time);
        }
        else if (packet is CameraPacket c) ReceivePhoto(c, time);
        else if (packet is LaserPacket l) ReceiveLaser(l);
        else if (packet is LidarPacket d) ReceiveLidar(d);
    }

    private readonly MotionDetector _motion = new();
    private readonly List<(Vec3 Point, double Time)> _moving = new();

    /// <summary>Returns from moving things in the last <see cref="MovingMemory"/> s (map frame), oldest first.</summary>
    public IReadOnlyList<(Vec3 Point, double Time)> Moving => _moving;
    public const double MovingMemory = 2.5;
    public int MovingSeen { get; private set; }

    private void DetectMotion(TofPacket f, double time)
    {
        var (p, q) = _p.ScanMatch ? (Matcher.Correct(f).Position, Matcher.Correct(f).Attitude) : (f.EstimatedPosition, f.EstimatedAttitude);
        Vec3 origin = p + Mat3.FromQuat(q) * f.MountPosition;
        foreach (Vec3 v in _motion.Add(origin, Mapper.FrameRays(f, q), Map.FloorZ ?? p.Z - 0.11))
        {
            _moving.Add((v, time));
            MovingSeen++;
        }
        int old = 0;
        while (old < _moving.Count && time - _moving[old].Time > MovingMemory) old++;
        if (old > 0) _moving.RemoveRange(0, old);
    }

    /// <summary>Camera stills received so far, oldest first, each placed with the correction of its arrival.</summary>
    public IReadOnlyList<Photo> Photos => _photos;
    private readonly List<Photo> _photos = new();

    /// <summary>Raised with every received still.</summary>
    public event Action<Photo>? PhotoReceived;

    /// <summary>Stores the still with its corrected pose. The reference also paints map cells with the photo's colours
    /// (<c>fuseCam</c>); the base station keeps the point cloud in its own colours instead (docs/DECISIONS.md).</summary>
    private readonly List<LaserPacket> _laserLog = new();

    /// <summary>Laser points (3 mm cells), placed with the corrected pose. Rebuilt with the map.</summary>
    public LaserMap Laser { get; }
    public int LaserFramesReceived => _laserLog.Count;
    /// <summary>Raised with the new points of each laser frame.</summary>
    public event Action<IReadOnlyList<Vec3>>? LaserPoints;

    /// <summary>Reference: <c>base_receive_laser</c> (the simulation-only error statistics are not ported).</summary>
    private void ReceiveLaser(LaserPacket l)
    {
        _laserLog.Add(l);
        var (p, q) = _p.ScanMatch ? Matcher.Correct(l) : (l.EstimatedPosition, l.EstimatedAttitude);
        List<Vec3> pts = LaserMap.Triangulate(l, p, q);
        foreach (Vec3 v in pts) Laser.Add(v);
        LaserPoints?.Invoke(pts);
    }

    private readonly List<LidarPacket> _lidarLog = new();
    public int LidarPacketsReceived => _lidarLog.Count;
    public long LidarPointsReceived { get; private set; }

    /// <summary>Lidar points go into the same fine cloud as the laser's, placed with the corrected pose.</summary>
    private void ReceiveLidar(LidarPacket d)
    {
        _lidarLog.Add(d);
        LidarPointsReceived += d.Count;
        var (p, q) = _p.ScanMatch ? Matcher.Correct(d) : (d.EstimatedPosition, d.EstimatedAttitude);
        Vec3[] pts = d.Place(p, q);
        foreach (Vec3 v in pts) Laser.Add(v);
        LaserPoints?.Invoke(pts);
    }

    /// <summary>After the map moved: every laser frame again with the current correction (the reference places each
    /// with its frame's own solved pose; close enough for now).</summary>
    private void RebuildLaser()
    {
        Laser.Clear();
        foreach (LaserPacket l in _laserLog)
        {
            var (p, q) = _p.ScanMatch ? Matcher.Correct(l) : (l.EstimatedPosition, l.EstimatedAttitude);
            foreach (Vec3 v in LaserMap.Triangulate(l, p, q)) Laser.Add(v);
        }
        foreach (LidarPacket d in _lidarLog)
        {
            var (p, q) = _p.ScanMatch ? Matcher.Correct(d) : (d.EstimatedPosition, d.EstimatedAttitude);
            foreach (Vec3 v in d.Place(p, q)) Laser.Add(v);
        }
    }

    private void ReceivePhoto(CameraPacket c, double time)
    {
        var (p, q) = _p.ScanMatch ? Matcher.Correct(c) : (c.EstimatedPosition, c.EstimatedAttitude);
        var photo = new Photo(c, p, q, time);
        _photos.Add(photo);
        PhotoReceived?.Invoke(photo);
    }

    /// <summary>Height error of the last batch with a stance floor fix [m] (map floor minus where the foot was placed).</summary>
    public double? LastStanceDz { get; private set; }

    /// <summary>The robot stands on the floor: the median gap between each stance frame's foot and the map's floor
    /// around it moves the whole batch and the correction. Not in the reference (docs/LOCALIZATION.md).</summary>
    private List<PlacedFrame> StanceFloorFix(List<PlacedFrame> fix)
    {
        var gaps = new List<double>();
        foreach (PlacedFrame x in fix)
        {
            if (x.Packet.StanceFoot is not Vec3 o) continue;
            // the foot offset is in the robot's own estimate frame: turn it by the yaw the base added
            double dy = x.Attitude.Yaw - x.Packet.EstimatedAttitude.Yaw, c = Math.Cos(dy), s = Math.Sin(dy);
            var foot = new Vec3(x.Position.X + c * o.X - s * o.Y, x.Position.Y + s * o.X + c * o.Y, x.Position.Z + o.Z - _p.FootSole);
            if (Nav.FloorAround(foot, _p.StanceFloorRadius, _p.StanceFloorReach, prior: _p.StanceFloorPrior, spread: _p.StanceFloorSpread) is double fz) gaps.Add(fz - foot.Z);
        }
        if (gaps.Count < 2) return fix;
        gaps.Sort();
        double dz = gaps[gaps.Count / 2];
        LastStanceDz = dz;
        Matcher.ShiftZ(dz);
        return fix.ConvertAll(x => x with { Position = new Vec3(x.Position.X, x.Position.Y, x.Position.Z + dz) });
    }

    private void ReceiveTof(TofPacket frame, double time)
    {
        FramesReceived++;
        Matcher m = Matcher;
        if (!_p.ScanMatch)
        {
            var placed = new PlacedFrame(frame, frame.EstimatedPosition, frame.EstimatedAttitude);
            MapInsert(placed);
            LastFrame = placed; LastReceiveTime = time;
            if (FramesReceived % _p.Batch == 0) BatchDone(false);
            return;
        }
        if (frame.ResetCount != m.ResetCount)
        {
            if (_spin.Count > 0) FlushSpin(); // those frames belong to the old odometry
            if (m.ResetCount is not null) m.Restart(); // the robot was reset: its estimate restarted at the truth
            m.ResetCount = frame.ResetCount;
        }
        PlacedFrame fc = m.Correct(frame);
        m.RawBatch.Add(frame);
        LastFrame = fc; LastReceiveTime = time;
        m.Batch.Add(fc);
        if (m.Batch.Count < _p.Batch) return;

        MapCorrection before = m.Correction;
        List<PlacedFrame> fix = m.Register(Nav, new List<PlacedFrame>(m.Batch));
        if (_p.StanceFloor) fix = StanceFloorFix(fix);
        if (_p.FrameZ) fix = fix.ConvertAll(x => Matcher.RefineZ(Nav, x, -1));
        var rawB = new List<TofPacket>(m.RawBatch);
        m.Batch.Clear(); m.RawBatch.Clear();
        if (_p.SpinScan)
        {
            bool spinning = rawB.Exists(f => f.StanceFoot is not null && f.GyroRate > _p.SpinScanMinRate);
            if (spinning || (_spin.Count > 0 && rawB.Exists(f => f.StanceFoot is not null) && _spin.Count < _p.SpinScanMaxFrames / 2))
            {
                // spinning in place (or just stopped): the batch only moved the correction; its frames wait for the
                // whole turn
                if (_spin.Count == 0) m.BeginSpin(before);
                _spin.AddRange(rawB);
                _spinFix.AddRange(fix);
                if (_spin.Count >= _p.SpinScanMaxFrames) FlushSpin();
                else BatchDone(false);
                return;
            }
            if (_spin.Count > 0) FlushSpin();
        }
        Commit(rawB, fix);
    }

    private readonly List<TofPacket> _spin = new();
    private readonly List<PlacedFrame> _spinFix = new();

    /// <summary>Frames of the current spin not yet in the map (a preview until the turn is registered).</summary>
    public IReadOnlyList<PlacedFrame> PendingSpin => _spinFix;

    /// <summary>How far the held-back frames turned [rad] (the robot's own yaw, unwrapped).</summary>
    private double SpinTurn()
    {
        double turn = 0;
        for (int i = 1; i < _spin.Count; i++)
        {
            double d = _spin[i].EstimatedAttitude.Yaw - _spin[i - 1].EstimatedAttitude.Yaw;
            d -= 2 * Math.PI * Math.Round(d / (2 * Math.PI));
            turn += d;
        }
        return Math.Abs(turn);
    }

    /// <summary>
    /// Spin scans the base station trusts: the first one, and every later one that registered to them with enough
    /// information (or, where they do not reach, to the map). Spins register here first: unlike the map, which
    /// every frame updates and a drifting robot slowly redraws, these are never overwritten. Patrik's idea: overlapping
    /// scans snap together. Not in the reference (docs/LOCALIZATION.md).
    /// </summary>
    public Mapper? Anchors { get; private set; }
    public int AnchorScans { get; private set; }
    /// <summary>Path [m] at the last spin scan that was trusted.</summary>
    public double? LastSpinPath { get; private set; }

    /// <summary>The robot is back near a place it passed long ago and has not spun since: a scan spin here registers
    /// against the old scans and removes the drift (measured: 12-53 cm back to under 1 cm after a 10-16 m trip;
    /// docs/LOCALIZATION.md). The terminal asks the operator for it. Not in the reference.</summary>
    public bool SpinWanted => Matcher.LoopCandidatePath is double c && Matcher.Path - c < 0.8
                              && (LastSpinPath is not double s || s < c - 1.0);

    /// <summary>Registers the held-back spin as one scan and inserts it; a short turn goes in batch by batch.</summary>
    private void FlushSpin()
    {
        var raw = new List<TofPacket>(_spin);
        List<PlacedFrame> fix;
        if (SpinTurn() >= _p.SpinScanMinTurn)
        {
            Anchors ??= new Mapper(Bounds, 0.05, _p.ConeCarving);
            bool trusted, anchored = false;
            if (AnchorScans == 0)
            {
                fix = raw.ConvertAll(Matcher.Correct);
                trusted = true;
            }
            else
            {
                fix = Matcher.RegisterSpin(Anchors, raw);
                trusted = Matcher.LastSpinApplied;
                anchored = trusted;
                if (!trusted && (Matcher.LastSpin?.Used ?? 0) < 60 && Nav.Count > 0)
                {
                    // the scan does not overlap any anchor: the map is the best reference there is
                    fix = Matcher.RegisterSpin(Nav, raw);
                    trusted = Matcher.LastSpinApplied;
                }
            }
            if (_p.StanceFloor) fix = StanceFloorFix(fix);
            if (_p.FrameZ) fix = fix.ConvertAll(x => Matcher.RefineZ(Nav, x, -1));
            _spin.Clear(); _spinFix.Clear();
            bool closed = Commit(raw, fix);
            if (trusted)
            {
                if (Matcher.Graph is not null) _anchorNodes.Add(Matcher.LastNode);
                if (closed && Matcher.Graph is not null) RebuildAnchors(); // the frames moved with the graph
                else foreach (PlacedFrame x in fix) Anchors.Insert(x.Packet, x.Position, x.Attitude);
                AnchorScans++;
                LastSpinPath = Matcher.Path;
            }
            if (anchored && Matcher.Graph is not null)
            {
                // the spin sits on the anchors: hold it there and let the path since the last anchor follow
                Matcher.AnchorLast(new PoseSigma(_p.AnchorSigmaXy, _p.AnchorSigmaXy, _p.AnchorSigmaYaw));
                ApplyGraph();
            }
            return;
        }
        fix = new List<PlacedFrame>(_spinFix);
        _spin.Clear(); _spinFix.Clear();
        Commit(raw, fix);
    }

    private readonly List<int> _anchorNodes = new();

    /// <summary>Solves the pose graph and rebuilds the maps from the moved frames.</summary>
    private void ApplyGraph()
    {
        Matcher.OptimizeGraph();
        RebuildMaps();
        MapRebuilt?.Invoke();
        BatchDone(true);
    }

    private void RebuildMaps()
    {
        var map = NewMap();
        foreach (Matcher.LogEntry e in Matcher.Log)
        {
            PlacedFrame g = Matcher.Place(e);
            map.Insert(g.Packet, g.Position, g.Attitude);
        }
        Map = map;
        MapGeneration++;
        RebuildLaser();
        NewNav();
        if (NavMap is not null)
            foreach (Matcher.LogEntry e in Matcher.Log)
            {
                PlacedFrame g = Matcher.Place(e);
                NavMap.Insert(g.Packet, g.Position, g.Attitude);
            }
        RebuildAnchors();
    }

    /// <summary>The anchor map from the anchor spins at their current placement (graph mode).</summary>
    private void RebuildAnchors()
    {
        if (Anchors is null || Matcher.Graph is null) return;
        var a = new Mapper(Bounds, 0.05, _p.ConeCarving);
        foreach (int node in _anchorNodes)
        {
            var (first, count) = Matcher.NodeFrames(node);
            for (int k = first; k < first + count; k++)
            {
                PlacedFrame g = Matcher.Place(Matcher.Log[k]);
                a.Insert(g.Packet, g.Position, g.Attitude);
            }
        }
        Anchors = a;
    }

    /// <summary>Loop closure check, then insert and record; true if a loop closed (the maps were rebuilt).
    /// Reference: the tail of <c>base_receive</c>.</summary>
    private bool Commit(List<TofPacket> rawB, List<PlacedFrame> fix)
    {
        Matcher m = Matcher;
        if (_p.LoopClose && m.TryLoop(fix) is MatchResult lr)
        {
            m.Record(rawB, fix);
            if (m.Graph is not null)
            {
                m.AddLoopEdge(lr);
                ApplyGraph();
                return true;
            }
            Map = m.CloseLoop(lr);
            MapGeneration++;
            NewNav();
            if (NavMap is not null)
                foreach (Matcher.LogEntry e in m.Log)
                {
                    PlacedFrame g = Matcher.Place(e);
                    NavMap.Insert(g.Packet, g.Position, g.Attitude);
                }
            MapRebuilt?.Invoke();
            BatchDone(true);
            return true;
        }
        foreach (PlacedFrame x in fix) MapInsert(x);
        m.Record(rawB, fix);
        BatchDone(false);
        return false;
    }
}
