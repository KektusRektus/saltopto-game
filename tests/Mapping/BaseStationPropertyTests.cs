using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Mapping;

/// <summary>Properties of the base station map, scored against the truth (which only tests and debug views may see).</summary>
public class BaseStationPropertyTests
{
    private readonly ITestOutputHelper _out;
    public BaseStationPropertyTests(ITestOutputHelper output) => _out = output;

    private static readonly Lazy<Terrain> Bunker7 = new(() => BunkerGenerator.Generate(7).Terrain);

    /// <summary>How far shown cells sit from the true surface: first inside/outside flip along the axes, up to 15 cm
    /// (16 cm if none). Grass and leaves left out. Reference: <c>Mapper.truthError</c> (every cell instead of a
    /// random sample).</summary>
    internal static (double Median, double P90, int N) TruthError(Mapper m, Terrain ter)
    {
        var e = new List<double>();
        Vec3[] dirs = { Vec3.UnitX, -Vec3.UnitX, Vec3.UnitY, -Vec3.UnitY, Vec3.UnitZ, -Vec3.UnitZ };
        for (int s = 0; s < m.Count; s++)
        {
            if (!m.Show(s)) continue;
            Vec3 q = m.DisplayPosition(s);
            if (ter.InGrass(q) || ter.VegetationAt(q, 0.05)) continue;
            bool inside = ter.SolidAt(q);
            double d = 0.16;
            for (int k = 1; k <= 75 && d > 0.15; k++)
                foreach (Vec3 u in dirs)
                    if (ter.SolidAt(q + u * (k * 0.002)) != inside) { d = k * 0.002; break; }
            e.Add(d);
        }
        e.Sort();
        return e.Count == 0 ? (double.NaN, double.NaN, 0) : (e[e.Count / 2], e[(int)(e.Count * 0.9)], e.Count);
    }

    [Fact]
    public void Scan_matching_keeps_the_map_closer_to_the_truth_than_raw_odometry()
    {
        var frames = MapFrames.All.Select(f => f.Packet).ToList();
        var raw = new BaseStation(new BaseStationParams { ScanMatch = false }, MapBounds.Bunker);
        var matched = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        foreach (TofPacket f in frames) { raw.Receive(f, f.Time); matched.Receive(f, f.Time); }
        var er = TruthError(raw.Map, Bunker7.Value);
        var em = TruthError(matched.Map, Bunker7.Value);
        _out.WriteLine($"raw odometry: median {er.Median:F3} m, p90 {er.P90:F3} m ({er.N} cells); scan matched: median {em.Median:F3} m, p90 {em.P90:F3} m ({em.N} cells)");
        Assert.True(em.N > 500, "the map must show a room's worth of cells");
        Assert.True(em.Median < 0.04, $"median error {em.Median} m");
        Assert.True(em.P90 < er.P90, $"p90 {em.P90} m with matching vs {er.P90} m without");
        Assert.True(matched.Matcher.Loops >= 1);
    }

    [Fact]
    public void A_robot_reset_restarts_the_correction_but_keeps_the_map()
    {
        var frames = MapFrames.All.Select(f => f.Packet).Take(150).ToList();
        var bs = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        foreach (TofPacket f in frames) bs.Receive(f, f.Time);
        Assert.False(bs.Correction.IsZero);
        int cells = bs.Map.Count;
        TofPacket last = frames[^1];
        var reset = new TofPacket
        {
            Time = last.Time + 0.1, Sequence = last.Sequence + 1, Zones = last.Zones, FieldOfView = last.FieldOfView, Depression = last.Depression,
            MountPosition = last.MountPosition, Ranges = last.Ranges, Valid = last.Valid, TargetCount = last.TargetCount,
            TargetDistance = last.TargetDistance, TargetSigma = last.TargetSigma, TargetSignal = last.TargetSignal, TargetReflectance = last.TargetReflectance,
            EstimatedPosition = last.EstimatedPosition, EstimatedAttitude = last.EstimatedAttitude, GyroRate = 0, ResetCount = last.ResetCount + 1,
            AppliedCorrection = null,
        };
        bs.Receive(reset, reset.Time);
        Assert.True(bs.Correction.IsZero);
        Assert.Equal(cells, bs.Map.Count);
        Assert.Equal(reset.EstimatedPosition, bs.LastFrame!.Value.Position);
    }

    [Fact]
    public void Zones_without_a_return_where_the_floor_should_be_are_remembered_as_dark()
    {
        TofPacket f0 = MapFrames.All[0].Packet;
        int n = f0.Zones * f0.Zones;
        var none = new TofPacket
        {
            Time = 0, Sequence = 1, Zones = f0.Zones, FieldOfView = f0.FieldOfView, Depression = f0.Depression, MountPosition = f0.MountPosition,
            Ranges = new float[n], Valid = new byte[n], TargetCount = new byte[n], TargetDistance = new float[n * TofPacket.MaxTargets],
            TargetSigma = new float[n * TofPacket.MaxTargets], TargetSignal = new float[n * TofPacket.MaxTargets], TargetReflectance = new float[n * TofPacket.MaxTargets],
            EstimatedPosition = new Vec3(0, 0, 0.2), EstimatedAttitude = Quat.Identity, GyroRate = 0, ResetCount = 1, AppliedCorrection = null,
        };
        var m = new Mapper(MapBounds.Bunker, 0.05);
        for (int i = 0; i < 3; i++) m.Insert(none, none.EstimatedPosition, none.EstimatedAttitude);
        Assert.Equal(0, m.Count);
        var dark = m.DarkSquares();
        Assert.NotEmpty(dark);
        // the lower rows look at the floor about 0.3 to 1.5 m ahead (+x): every square is in front, seen three times
        Assert.All(dark, d => Assert.True(d.Count >= 3));
        Assert.True(m.DarkCount(new Vec3(0.6, 0, 0)) >= 3);
        Assert.Equal(0, m.DarkCount(new Vec3(-1, 0, 0)));
    }

    [Fact]
    public void Display_snapshots_are_prepared_by_the_base_station_and_runs_repeat_exactly()
    {
        BaseStation Run()
        {
            var bs = new BaseStation(new BaseStationParams { DisplayEveryBatches = 2 }, MapBounds.Bunker);
            foreach (MapFrame f in MapFrames.All) bs.Receive(f.Packet, f.Packet.Time);
            return bs;
        }
        BaseStation a = Run(), b = Run();
        Assert.Equal(a.Correction, b.Correction);
        Assert.Equal(a.Map.Count, b.Map.Count);
        Assert.True(a.DisplaySerial > 10);
        Assert.NotNull(a.DisplayPoints);
        Assert.True(a.DisplayPoints!.Count > 500);
        var chunks = a.TakeChunkUpdates(out bool clear);
        Assert.True(clear, "a loop closure replaced the map");
        Assert.NotEmpty(chunks);
        Assert.Empty(a.TakeChunkUpdates(out _));
    }
}
