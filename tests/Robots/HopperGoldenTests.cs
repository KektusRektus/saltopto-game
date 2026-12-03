using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Saltopto.Tests.Golden;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Robots;

/// <summary>
/// The hopper (body, leg, ratchet, winch, props, battery, IMU, estimator, controller) against the JS reference run
/// in isolation with its own rng (golden file robot_bunker7_rng4242, tools/golden/export.js section 7).
/// </summary>
public class HopperGoldenTests
{
    private readonly ITestOutputHelper _out;
    public HopperGoldenTests(ITestOutputHelper output) => _out = output;

    internal sealed record Sample(double T, Vec3 P, Vec3 V, Quat Q, Vec3 W, double C, double CLock, string Phase, bool Contact, double Soc, int Hops);

    internal sealed record RefEvent(double T, string Name, double Apex, double Hop);

    internal sealed record Run(List<Sample> Ref, List<Sample> Port, List<RefEvent> RefEvents, List<RobotEvent> PortEvents);

    private static readonly Lazy<Run> Cached = new(Simulate);

    private static string PhaseName(Sim.Firmware.HopPhase p) => p.ToString().ToUpperInvariant();

    private static Run Simulate()
    {
        using var doc = GoldenData.Load("robot_bunker7_rng4242");
        JsonElement g = doc.RootElement;
        var refSamples = g.GetProperty("rec").EnumerateArray().Select(e => new Sample(
            e.Num("t"), e.GetProperty("p").Vec3(), e.GetProperty("v").Vec3(), e.GetProperty("q").Quat(), e.GetProperty("w").Vec3(),
            e.Num("c"), e.Num("cLock"), e.GetProperty("phase").GetString()!, e.GetProperty("contact").GetBoolean(), e.Num("soc"),
            e.GetProperty("hops").GetInt32())).ToList();
        var refEvents = g.GetProperty("events").EnumerateArray().Select(e => new RefEvent(e.Num("t"), e.GetProperty("name").GetString()!,
            e.TryGetProperty("apex", out var ap) ? ap.GetDouble() : 0, e.TryGetProperty("hop", out var hp) ? hp.GetDouble() : 0)).ToList();

        BunkerLevel level = BunkerGenerator.Generate(g.GetProperty("terrainSeed").GetInt32());
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(g.GetProperty("rngSeed").GetInt32()), level.Spawn);

        var port = new List<Sample>();
        void Snap() => port.Add(new Sample(world.Time, h.Position, h.Velocity, h.Attitude, h.AngularVelocity, h.Leg.Compression,
            h.Leg.RatchetPosition, PhaseName(h.Phase), h.Contact, h.Battery.Soc, h.Hops));
        Snap();
        foreach (JsonElement step in g.GetProperty("scenario").EnumerateArray())
        {
            double secs = step[0].GetDouble();
            JsonElement change = step[1];
            if (change.TryGetProperty("stick", out var st)) h.Input.Stick = new Vec2(st[0].GetDouble(), st[1].GetDouble());
            if (change.TryGetProperty("jump", out var j)) h.Input.Jump = j.GetBoolean();
            long n = (long)MathUtil.JsRound(secs / World.Dt);
            for (long i = 0; i < n; i++)
            {
                world.Step();
                if (world.Steps % 100 == 0) Snap();
            }
        }
        return new Run(refSamples, port, refEvents, h.Events.ToList());
    }

    [Fact]
    public void Default_parameters_match_the_reference()
    {
        using var doc = GoldenData.Load("robot_bunker7_rng4242");
        JsonElement p = doc.RootElement.GetProperty("params");
        var hp = new HopperParams();
        Assert.Equal(p.GetProperty("I").Vec3(), hp.Inertia);
        Assert.Equal(p.Num("mB"), hp.BodyMass);
        Assert.Equal(p.Num("cdA"), hp.DragArea);
        Assert.Equal(p.Num("tdMax"), hp.TouchdownMaxTilt);
        Assert.Equal(p.Num("releaseTol"), hp.ReleaseTolerance);
        Assert.Equal(p.Num("accClip"), hp.AccClip);
        Assert.Equal(p.Num("scanRate"), hp.ScanRate);
        Assert.Equal(p.Num("gyroBias"), hp.GyroBias);
    }

    /// <summary>docs/ARCHITECTURE.md: hop trajectories within 1e-6 m for the first 0.5 s. Measured 2026-12-03:
    /// 1e-9 m holds until ~1.1 s, 1e-6 m until ~3.6 s (Windows); the gap is libm (DECISIONS.md).</summary>
    [Fact]
    public void Trajectory_matches_within_1e6_m_for_the_first_half_second()
    {
        Run r = Cached.Value;
        Assert.Equal(r.Ref.Count, r.Port.Count);
        for (int i = 0; i < r.Ref.Count && r.Ref[i].T <= 0.5 + 1e-9; i++)
        {
            Sample a = r.Ref[i], b = r.Port[i];
            Assert.True((a.P - b.P).Length < 1e-6, $"t={a.T}: position {a.P} vs {b.P}");
            Assert.True(Math.Abs(a.C - b.C) < 1e-6, $"t={a.T}: leg {a.C} vs {b.C}");
            Assert.Equal(a.Phase, b.Phase);
            Assert.Equal(a.Contact, b.Contact);
        }
    }

    /// <summary>After the exact window (docs/ARCHITECTURE.md: then compare statistics): the same sequence of real
    /// hop events, real hops within 1 % in apex height and length, releases and their lift-offs within
    /// 1 ms, energy used within 1 %, end position within 1 cm after 11 s.
    /// The bounces after a landing are left out: they are chaotic, and Linux and Windows libm (1 ulp apart) already
    /// disagree on how many there are and how high they go (CI, 2026-12-03; DECISIONS.md).</summary>
    [Fact]
    public void Hop_statistics_match_over_the_whole_run()
    {
        Run r = Cached.Value;
        var refHops = RealHopEvents(r.RefEvents.Select(e => (e.Name, e.Apex)).ToList()).Select(i => r.RefEvents[i]).ToList();
        var portHops = RealHopEvents(r.PortEvents.Select(e => (e.Name, e.Value)).ToList()).Select(i => r.PortEvents[i]).ToList();
        Assert.Equal(refHops.Select(e => e.Name), portHops.Select(e => e.Name));
        Assert.True(refHops.Count(e => e.Name == "touchdown") >= 3, "the scenario must contain real hops");
        // Collect every mismatch so one CI run shows the whole picture.
        var bad = new List<string>();
        void Check(bool ok, string what) { if (!ok) bad.Add(what); }
        for (int i = 0; i < refHops.Count; i++)
        {
            RefEvent a = refHops[i];
            RobotEvent b = portHops[i];
            if (a.Name is "release" or "liftoff") Check(Math.Abs(a.T - b.T) < 1e-3, $"{a.Name} at {a.T} vs {b.T}");
            if (a.Name == "touchdown")
            {
                Check(a.Apex > 0.05, $"real hop with an apex of only {a.Apex} m at {a.T}");
                Check(Math.Abs(a.Apex - b.Value) < 0.01 * a.Apex, $"touchdown {a.T:F3}: apex {a.Apex} vs {b.Value}");
                Check(Math.Abs(a.Hop - b.Value2) < 0.01 * Math.Max(a.Hop, 0.01), $"touchdown {a.T:F3}: hop length {a.Hop} vs {b.Value2}");
            }
        }
        Sample end = r.Ref[^1], endPort = r.Port[^1];
        Check(Math.Abs((1 - end.Soc) - (1 - endPort.Soc)) < 0.01 * (1 - end.Soc), $"energy used {1 - end.Soc} vs {1 - endPort.Soc}");
        Check((end.P - endPort.P).Length < 0.01, $"end position {end.P} vs {endPort.P}");
        Assert.True(bad.Count == 0, string.Join(Environment.NewLine, bad));
    }

    /// <summary>Indices of the events that belong to real hops: every event other than lift-off and touchdown, a
    /// lift-off right after a release, and the first touchdown after such a lift-off. Rebounds are left out, however
    /// high (one of 5 cm already differs between platforms).</summary>
    private static IEnumerable<int> RealHopEvents(List<(string Name, double Apex)> events)
    {
        bool inRealHop = false;
        for (int i = 0; i < events.Count; i++)
        {
            string name = events[i].Name;
            bool keep;
            if (name == "liftoff")
            {
                keep = inRealHop = i > 0 && events[i - 1].Name == "release";
            }
            else if (name == "touchdown")
            {
                keep = inRealHop;
                inRealHop = false;
            }
            else keep = true;
            if (keep) yield return i;
        }
    }

    [Fact]
    public void Report_divergence()
    {
        Run r = Cached.Value;
        double? t9 = null, t6 = null, t3 = null;
        for (int i = 0; i < r.Ref.Count; i++)
        {
            double d = (r.Ref[i].P - r.Port[i].P).Length;
            if (d > 1e-9 && t9 is null) t9 = r.Ref[i].T;
            if (d > 1e-6 && t6 is null) t6 = r.Ref[i].T;
            if (d > 1e-3 && t3 is null) t3 = r.Ref[i].T;
        }
        _out.WriteLine($"position diverges beyond 1e-9 m at t={t9}, 1e-6 m at t={t6}, 1e-3 m at t={t3}");
        _out.WriteLine("ref events:  " + string.Join(" ", r.RefEvents.Select(e => $"{e.Name[0]}@{e.T:F4}")));
        _out.WriteLine("port events: " + string.Join(" ", r.PortEvents.Select(e => $"{e.Name[0]}@{e.T:F4}")));
        Sample a = r.Ref[^1], b = r.Port[^1];
        _out.WriteLine($"end: ref p={a.P} hops={a.Hops} soc={a.Soc:R}; port p={b.P} hops={b.Hops} soc={b.Soc:R}");
    }
}
