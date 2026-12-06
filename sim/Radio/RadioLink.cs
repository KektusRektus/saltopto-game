using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Sim.Radio;

/// <summary>Where a hop's signal comes from: received power [dBm], obstruction loss [dB], distance [m].</summary>
public readonly record struct HopLoss(double Rssi, double Obstruction, double Distance);

/// <summary>
/// The robot's radio link to the base station (optionally through relays): log-distance path loss plus the solid
/// material on the line of sight, slow fading, packet error rate from RSSI, one packet in the air at a time with
/// retries and store-and-forward. Owns its random stream. Reference: <c>class Link</c>.
/// </summary>
public sealed class RadioLink
{
    private sealed class Entry
    {
        public required Packet Packet;
        public double? Backoff;
    }

    private sealed class InFlight
    {
        public required Entry Entry;
        public required double Done;
        public required int Tries;
    }

    private readonly LinkParams _p;
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly Queue<Entry> _queue = new();
    private readonly Queue<(double T, int Bytes)> _rxLog = new();
    private InFlight? _inflight;
    private int _relayVersionSeen = -1;
    private double[] _nodeBest = [];
    private Vec3[] _nodes = [];

    public RadioLink(LinkParams p, ITerrain terrain, Rng rng, Vec2 basePosition)
    {
        _p = p;
        _terrain = terrain;
        _rng = rng;
        BasePosition = basePosition;
    }

    public LinkParams Params => _p;
    public Vec2 BasePosition { get; }
    /// <summary>Radio relays dropped by the robot (antenna positions). Bump <see cref="RelayVersion"/> after a change.</summary>
    public List<Vec3> Relays { get; } = new();
    public int RelayVersion { get; set; }

    /// <summary>Relays still carried by the robot.</summary>
    public int RelaysLeft => _p.MaxRelays - Relays.Count;

    /// <summary>The robot drops a relay where it stands (antenna 6 cm above the ground); false when none are left.
    /// Reference: <c>Sim.dropRelay</c>.</summary>
    public bool DropRelay(Vec3 robotPosition)
    {
        if (Relays.Count >= _p.MaxRelays) return false;
        Relays.Add(new Vec3(robotPosition.X, robotPosition.Y, _terrain.Height(robotPosition.X, robotPosition.Y) + 0.06));
        RelayVersion++;
        return true;
    }
    /// <summary>Until this time the channel is jammed (something very close to the antenna).</summary>
    public double JamUntil { get; set; }

    /// <summary>Called at the base station side for every packet that arrived, with the arrival time.</summary>
    public Action<Packet, double>? Delivered { get; set; }

    public double Rssi { get; private set; } = -40;
    public double Fade { get; private set; }
    public double ObstructionLoss { get; private set; }
    public double Distance { get; private set; }
    /// <summary>Packet error rate at the current RSSI.</summary>
    public double PacketErrorRate { get; private set; }
    /// <summary>Node the signal goes through: 0 = base station, i = relay i - 1.</summary>
    public int Via { get; private set; }
    public double Latency { get; private set; }
    /// <summary>Time the robot last saw an acknowledgement [s] (-9 = never).</summary>
    public double LastAckTime { get; private set; } = -9;
    public int Transmitted { get; private set; }
    public int Received { get; private set; }
    public int Lost { get; private set; }
    public int Retries { get; private set; }
    public long BytesReceived { get; private set; }
    public double AirTime { get; private set; }
    public int Queued => _queue.Count;
    private double _busyUntil;

    /// <summary>One radio hop. Reference: <c>Link.hopLoss</c>.</summary>
    public HopLoss Hop(Vec3 a, Vec3 b, bool lowEnd)
    {
        double d = Math.Max(0.3, (a - b).Length);
        double blocked = 0;
        int n = (int)Math.Ceiling(d / 0.05);
        for (int i = 1; i < n; i++)
        {
            double t = (double)i / n;
            if (_terrain.SolidAt(new Vec3(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t, a.Z + (b.Z - a.Z) * t))) blocked += d / n;
        }
        double obs = Math.Min(_p.MaxObstructionLoss, blocked * _p.WallLossPerMetre + (blocked > 0 ? 6 : 0)) + (lowEnd ? 4 : 0);
        return new HopLoss(_p.TxPower + 2 + 2 - (40 + 10 * _p.PathLossExponent * Math.Log10(d)) - obs, obs, d);
    }

    /// <summary>New channel state for the robot at <paramref name="robotPosition"/> (truth: physics decides).
    /// Reference: <c>Link.updateChannel</c> (every 50 ms).</summary>
    public void UpdateChannel(double time, Vec3 robotPosition)
    {
        Vec3 a = robotPosition + new Vec3(0, 0, 0.08);
        if (_relayVersionSeen != RelayVersion || _nodes.Length == 0)
        {
            // relay chain: best bottleneck signal from each node back to the base (links between nodes are cached)
            _relayVersionSeen = RelayVersion;
            var nodes = new List<Vec3> { new(BasePosition.X, BasePosition.Y, _terrain.Height(BasePosition.X, BasePosition.Y) + _p.BaseAntennaHeight) };
            nodes.AddRange(Relays);
            int m = nodes.Count;
            var best = new double[m];
            Array.Fill(best, -999);
            best[0] = 99;
            var l = new double[m, m];
            for (int i = 0; i < m; i++)
                for (int j = 0; j < m; j++) l[i, j] = i == j ? 99 : Hop(nodes[i], nodes[j], true).Rssi;
            for (int it = 0; it < m; it++)
                for (int i = 1; i < m; i++)
                    for (int j = 0; j < m; j++)
                        if (i != j) best[i] = Math.Max(best[i], Math.Min(best[j], l[i, j]));
            _nodes = nodes.ToArray();
            _nodeBest = best;
        }
        bool ground = robotPosition.Z - _terrain.Height(robotPosition.X, robotPosition.Y) < 0.4;
        double bestR = -999;
        int via = 0;
        HopLoss h0 = default;
        for (int i = 0; i < _nodes.Length; i++)
        {
            HopLoss h = Hop(a, _nodes[i], ground);
            double v = Math.Min(h.Rssi, _nodeBest[i]);
            if (i == 0) h0 = h;
            if (v > bestR)
            {
                bestR = v;
                via = i;
            }
        }
        Fade = Fade * 0.98 + _rng.NextGaussian() * _p.FadingSigma * Math.Sqrt(1 - 0.98 * 0.98);
        ObstructionLoss = h0.Obstruction;
        Distance = h0.Distance;
        Via = via;
        Rssi = bestR + Fade;
        if (time < JamUntil) Rssi = -120;
        PacketErrorRate = 1 / (1 + Math.Exp((Rssi + 91) / 2));
        if (Ideal)
        {
            Rssi = -40;
            PacketErrorRate = 0;
        }
    }

    /// <summary>Debug only (the operator terminal's debug panel): a perfect channel everywhere, so long expeditions can
    /// be tried without relays. Not in the reference; off in every real mission.</summary>
    public bool Ideal { get; set; }

    /// <summary>Queues a packet for sending. Reference: <c>Link.push</c>.</summary>
    public void Push(Packet packet)
    {
        _queue.Enqueue(new Entry { Packet = packet });
        if (_queue.Count > _p.MaxQueue)
        {
            _queue.Dequeue();
            Lost++;
        }
    }

    /// <summary>Radio power draw at <paramref name="time"/> [W]. Reference: <c>Link.radioPower</c>.</summary>
    public double Power(double time) => time < _busyUntil ? _p.TxPowerDraw : 0.0;

    /// <summary>Throughput over the last second [kbit/s].</summary>
    public double Throughput
    {
        get
        {
            long b = 0;
            foreach ((double _, int bytes) in _rxLog) b += bytes;
            return b * 8 / 1000.0;
        }
    }

    /// <summary>Finishes the packet in the air, starts the next one. Reference: <c>Link.process</c> (every 1 ms).</summary>
    public void Process(double t)
    {
        if (_inflight is { } f && t >= f.Done)
        {
            if (_rng.NextDouble() > PacketErrorRate)
            {
                Received++;
                int bytes = f.Entry.Packet.Bytes;
                BytesReceived += bytes;
                Latency = t + 0.002 - f.Entry.Packet.Time;
                LastAckTime = t; // the robot sees the ESP-NOW ACK
                _rxLog.Enqueue((t, bytes));
                Delivered?.Invoke(f.Entry.Packet, t);
                _queue.Dequeue();
            }
            else
            {
                f.Tries++;
                Retries++;
                // The reference starts every attempt with tries = 0 (`this._tries` is never set), so a packet is never
                // given up after 3 tries: it is retried until it gets through. Ported as is.
                if (f.Tries > 3)
                {
                    if (_p.StoreForward) f.Entry.Backoff = t + 0.05;
                    else
                    {
                        _queue.Dequeue();
                        Lost++;
                    }
                }
            }
            _inflight = null;
        }
        if (_inflight is null && _queue.Count > 0 && t >= _busyUntil)
        {
            Entry e = _queue.Peek();
            if (e.Backoff is { } bo && t < bo) return;
            int bytes = e.Packet.Bytes;
            double air = 0.0004 + bytes * 8 / 1e6;
            _inflight = new InFlight { Entry = e, Done = t + air, Tries = 0 };
            _busyUntil = t + air + 0.0002 + _rng.NextDouble() * 0.0005;
            Transmitted++;
            AirTime += air;
        }
        while (_rxLog.Count > 0 && _rxLog.Peek().T < t - 1) _rxLog.Dequeue();
    }

    /// <summary>The base station's current correction, sent down every 0.5 s when it differs from what the robot
    /// applied (wired by whoever runs the base station; null = no downlink).</summary>
    public Func<MapCorrection>? CorrectionSource { get; set; }
    public int CorrectionsSent { get; private set; }
    public int CorrectionsReceived { get; private set; }

    /// <summary>Sends the correction down; true if it arrived. Reference: the downlink in <c>Sim.step</c>.</summary>
    /// <summary>The operator's settings go down to the robot (same chance as a correction). Not in the reference
    /// (there the settings panel writes the robot's parameters directly).</summary>
    public bool SendCommand()
    {
        CommandsSent++;
        bool ok = Rssi > -92 && _rng.NextDouble() > Math.Min(0.95, PacketErrorRate);
        if (ok) CommandsReceived++;
        return ok;
    }

    public int CommandsSent { get; private set; }
    public int CommandsReceived { get; private set; }

    public bool SendCorrection()
    {
        CorrectionsSent++;
        bool ok = Rssi > -92 && _rng.NextDouble() > Math.Min(0.95, PacketErrorRate);
        if (ok) CorrectionsReceived++;
        return ok;
    }
}
