using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Tests.Golden;

namespace Saltopto.Tests.Mapping;

/// <summary>A frame of the golden map scenario (tools/golden/export.js section 10): the packet and the pose it carries.</summary>
internal sealed record MapFrame(TofPacket Packet, Vec3 Position, Quat Attitude);

internal static class MapFrames
{
    private static readonly Lazy<List<MapFrame>> Cached = new(Load);

    /// <summary>The frames as the base station receives them: dToF along two laps of the start room of bunker 7, with
    /// a drifting pose estimate.</summary>
    public static List<MapFrame> All => Cached.Value;

    private static float[] Floats(JsonElement e) => e.EnumerateArray().Select(x => (float)x.GetDouble()).ToArray();
    private static byte[] Bytes(JsonElement e) => e.EnumerateArray().Select(x => (byte)x.GetInt32()).ToArray();

    private static List<MapFrame> Load()
    {
        using var doc = GoldenData.Load("map_bunker7_frames");
        var list = new List<MapFrame>();
        foreach (JsonElement f in doc.RootElement.GetProperty("frames").EnumerateArray())
        {
            if (f.GetProperty("MT").GetInt32() != TofPacket.MaxTargets) throw new InvalidOperationException("targets per zone differ");
            Vec3 p = f.GetProperty("pHat").Vec3();
            Quat q = f.GetProperty("qHat").Quat();
            var packet = new TofPacket
            {
                Time = f.Num("t"), Sequence = f.GetProperty("seq").GetInt32(), Zones = f.GetProperty("N").GetInt32(),
                FieldOfView = f.Num("fov"), Depression = f.Num("dep"), MountPosition = f.GetProperty("pos").Vec3(),
                Ranges = Floats(f.GetProperty("ranges")), Valid = Bytes(f.GetProperty("valid")), TargetCount = Bytes(f.GetProperty("nT")),
                TargetDistance = Floats(f.GetProperty("tD")), TargetSigma = Floats(f.GetProperty("tSig")),
                TargetSignal = Floats(f.GetProperty("tSnr")), TargetReflectance = Floats(f.GetProperty("tRefl")),
                EstimatedPosition = p, EstimatedAttitude = q, GyroRate = f.Num("rate"), ResetCount = f.GetProperty("rc").GetInt32(),
                AppliedCorrection = null,
            };
            list.Add(new MapFrame(packet, p, q));
        }
        return list;
    }
}
