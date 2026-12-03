using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Tests.Golden;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Radio;

/// <summary>
/// The radio link against the JS reference run in isolation with its own rng (golden file link_bunker7_rng777,
/// tools/golden/export.js section 9): out through the walls for 8 s and back, frames every 1/15 s.
/// </summary>
public class LinkGoldenTests
{
    private readonly ITestOutputHelper _out;
    public LinkGoldenTests(ITestOutputHelper output) => _out = output;

    private sealed record Delivery(int Seq, double T, int Bytes);

    private static TofPacket Packet(double t, int seq)
    {
        var nT = new byte[64];
        for (int k = 0; k < 64; k++) nT[k] = (byte)((k * 7 + seq) % 3);
        return new TofPacket
        {
            Time = t, Sequence = seq, Zones = 8, FieldOfView = 0, Depression = 0, MountPosition = Vec3.Zero, Ranges = [], Valid = [],
            TargetCount = nT, TargetDistance = [], TargetSigma = [], TargetSignal = [], TargetReflectance = [], EstimatedPosition = Vec3.Zero,
            EstimatedAttitude = Quat.Identity, GyroRate = 0, ResetCount = 1, AppliedCorrection = null,
        };
    }

    private static readonly Lazy<(JsonDocument Doc, List<Delivery> Port, List<double[]> Channel, RadioLink Link, Terrain Terrain)> Run = new(() =>
    {
        JsonDocument doc = GoldenData.Load("link_bunker7_rng777");
        JsonElement g = doc.RootElement;
        BunkerLevel level = BunkerGenerator.Generate(g.GetProperty("terrainSeed").GetInt32());
        Terrain ter = level.Terrain;
        var link = new RadioLink(new LinkParams(), ter, new Rng(g.GetProperty("rngSeed").GetInt32()), level.Base);
        var port = new List<Delivery>();
        link.Delivered = (p, t) => port.Add(new Delivery(((TofPacket)p).Sequence, t, p.Bytes));
        double sx = level.Spawn.X, sy = level.Spawn.Y;
        Vec3 Path(double t0)
        {
            double t = t0 < 8 ? t0 : Math.Max(0, 16 - t0), x = sx + 0.45 * t, y = sy + 0.35 * t;
            return new Vec3(x, y, ter.Height(x, y) + 0.12 + 0.3 * Math.Max(0, Math.Sin(t * 4)));
        }
        var channel = new List<double[]>();
        int seq = 0;
        double tofT = 0, chanT = 0;
        for (int step = 1; step <= 20000; step++)
        {
            double t = step * 1e-3;
            if (t - tofT >= 1.0 / 15) { tofT = t; seq++; link.Push(Packet(t, seq)); }
            if (t - chanT >= 0.05) { chanT = t; link.UpdateChannel(t, Path(t)); }
            link.Process(t);
            if (step % 500 == 0)
                channel.Add([t, link.Rssi, link.PacketErrorRate, link.Fade, link.ObstructionLoss, link.Distance, link.Via, link.Queued, link.Power(t)]);
        }
        return (doc, port, channel, link, ter);
    });

    [Fact]
    public void Hop_loss_matches_between_fixed_points()
    {
        var (doc, _, _, link, _) = Run.Value;
        double worst = 0;
        foreach (JsonElement e in doc.RootElement.GetProperty("pairs").EnumerateArray())
        {
            HopLoss h = link.Hop(e.GetProperty("a").Vec3(), e.GetProperty("b").Vec3(), e.GetProperty("low").GetBoolean());
            Assert.Equal(e.Num("obs"), h.Obstruction);
            Assert.Equal(e.Num("d"), h.Distance);
            worst = Math.Max(worst, Math.Abs(e.Num("rssi") - h.Rssi));
        }
        _out.WriteLine($"worst rssi difference {worst:E2} dB");
        Assert.True(worst < 1e-12, $"rssi differs by {worst} dB"); // log10: libm
    }

    [Fact]
    public void Deliveries_channel_and_counters_match()
    {
        var (doc, port, channel, link, _) = Run.Value;
        JsonElement g = doc.RootElement;
        var refD = g.GetProperty("delivered").EnumerateArray().Select(e => new Delivery(e.GetProperty("seq").GetInt32(), e.Num("t"), e.GetProperty("bytes").GetInt32())).ToList();
        Assert.Equal(refD.Count, port.Count);
        for (int i = 0; i < refD.Count; i++)
        {
            Assert.Equal(refD[i].Seq, port[i].Seq);
            Assert.Equal(refD[i].Bytes, port[i].Bytes);
            Assert.Equal(refD[i].T, port[i].T, 12);
        }
        var refC = g.GetProperty("channel").EnumerateArray().ToList();
        Assert.Equal(refC.Count, channel.Count);
        double worst = 0;
        for (int i = 0; i < refC.Count; i++)
        {
            JsonElement c = refC[i];
            double[] p = channel[i];
            worst = Math.Max(worst, Math.Abs(c.Num("rssi") - p[1]));
            Assert.True(Math.Abs(c.Num("per") - p[2]) < 1e-12, $"per at {p[0]}");
            Assert.Equal(c.Num("obs"), p[4]);
            Assert.Equal(c.GetProperty("via").GetInt32(), (int)p[6]);
            Assert.Equal(c.GetProperty("queue").GetInt32(), (int)p[7]);
            Assert.Equal(c.Num("power"), p[8]);
        }
        _out.WriteLine($"{port.Count} deliveries match; worst rssi difference {worst:E2} dB");
        Assert.True(worst < 1e-9);
        JsonElement end = g.GetProperty("end");
        Assert.Equal(end.GetProperty("tx").GetInt32(), link.Transmitted);
        Assert.Equal(end.GetProperty("rx").GetInt32(), link.Received);
        Assert.Equal(end.GetProperty("lost").GetInt32(), link.Lost);
        Assert.Equal(end.GetProperty("retries").GetInt32(), link.Retries);
        Assert.Equal(end.GetProperty("bytesRx").GetInt64(), link.BytesReceived);
        Assert.Equal(end.GetProperty("queue").GetInt32(), link.Queued);
        Assert.Equal(end.Num("txTime"), link.AirTime, 9);
    }
}
