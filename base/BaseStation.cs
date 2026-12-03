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
        MapGeneration++;
    }

    /// <summary>A packet arrived over the radio at <paramref name="time"/>.</summary>
    public void Receive(Packet packet, double time)
    {
        if (packet is TofPacket f) ReceiveTof(f, time);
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
            return;
        }
        if (frame.ResetCount != m.ResetCount)
        {
            if (m.ResetCount is not null) m.Restart(); // the robot was reset: its estimate restarted at the truth
            m.ResetCount = frame.ResetCount;
        }
        PlacedFrame fc = m.Correct(frame);
        m.RawBatch.Add(frame);
        LastFrame = fc; LastReceiveTime = time;
        m.Batch.Add(fc);
        if (m.Batch.Count < _p.Batch) return;

        List<PlacedFrame> fix = m.Register(Nav, new List<PlacedFrame>(m.Batch));
        if (_p.FrameZ) fix = fix.ConvertAll(x => Matcher.RefineZ(Nav, x, -1));
        var rawB = new List<TofPacket>(m.RawBatch);
        m.Batch.Clear(); m.RawBatch.Clear();
        if (_p.LoopClose && m.TryLoop(fix) is MatchResult lr)
        {
            m.Record(rawB, fix);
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
            return;
        }
        foreach (PlacedFrame x in fix) MapInsert(x);
        m.Record(rawB, fix);
    }
}
