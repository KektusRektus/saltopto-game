using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Base;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Localization;

/// <summary>
/// Long trips through the bunker and back to the start: where the map doubles if no loop closes. Opt-in (slow):
/// set SALTOPTO_LOOPS=1, e.g. <c>SALTOPTO_LOOPS=1 tools/t.sh LoopClosureBenchmark</c>; the table goes to the test output.
/// </summary>
public class LoopClosureBenchmarkTests
{
    private readonly ITestOutputHelper _out;
    public LoopClosureBenchmarkTests(ITestOutputHelper output) => _out = output;

    /// <summary>Open-cell route from the spawn to the room whose path is closest to <paramref name="length"/> metres,
    /// as go-to steps about every 1.2 m (relative to the spawn), there and back the same way.</summary>
    internal static ScenarioStep[] Trip(BunkerLevel level, double length, double spacing = 1.2, bool spins = true)
    {
        int n = level.OpenN;
        double g = level.OpenCell, o = level.Terrain.Origin;
        int Cell(Vec2 p) => (int)Math.Floor((p.Y - o) / g) * n + (int)Math.Floor((p.X - o) / g);
        Vec2 Centre(int k) => new(o + (k % n + 0.5) * g, o + (k / n + 0.5) * g);
        // distance from walls (cells), so the route keeps to the middle of corridors
        var clear = new int[n * n];
        for (int k = 0; k < n * n; k++)
        {
            if (!level.Open[k]) continue;
            int i = k % n, j = k / n, r = 0;
            while (r < 4 && Enumerable.Range(-r - 1, 2 * r + 3).All(a => Enumerable.Range(-r - 1, 2 * r + 3).All(b =>
                       i + a >= 0 && j + b >= 0 && i + a < n && j + b < n && level.Open[(j + b) * n + i + a]))) r++;
            clear[k] = r;
        }
        var cost = new double[n * n];
        Array.Fill(cost, double.MaxValue);
        var prev = new int[n * n];
        int start = Cell(level.Spawn);
        cost[start] = 0;
        var pq = new PriorityQueue<int, double>();
        pq.Enqueue(start, 0);
        while (pq.TryDequeue(out int k, out double c))
        {
            if (c > cost[k]) continue;
            int i = k % n, j = k / n;
            foreach (var (a, b) in new[] { (1, 0), (-1, 0), (0, 1), (0, -1) })
            {
                int ii = i + a, jj = j + b, kk = jj * n + ii;
                if (ii < 0 || jj < 0 || ii >= n || jj >= n || !level.Open[kk] || clear[kk] < 1) continue;
                double nc = c + g * (1 + 2.0 / (1 + clear[kk]));
                if (nc < cost[kk]) { cost[kk] = nc; prev[kk] = k; pq.Enqueue(kk, nc); }
            }
        }
        Room target = level.Rooms.Where(r => cost[Cell(r.Center)] < double.MaxValue)
            .OrderBy(r => Math.Abs(cost[Cell(r.Center)] - length)).First();
        var path = new List<int>();
        for (int k = Cell(target.Center); k != start; k = prev[k]) path.Add(k);
        path.Reverse();
        var steps = new List<ScenarioStep>();
        if (spins) steps.Add(new ScenarioStep.Spin());
        var pts = new List<Vec2>();
        double since = 0;
        Vec2 last = level.Spawn;
        foreach (int k in path)
        {
            Vec2 p = Centre(k);
            since += (p - last).Length;
            last = p;
            if (since >= spacing) { pts.Add(p); since = 0; }
        }
        pts.Add(target.Center);
        foreach (Vec2 p in pts) steps.Add(new ScenarioStep.GoTo(p.X - level.Spawn.X, p.Y - level.Spawn.Y));
        if (spins && spacing < 2) steps.Add(new ScenarioStep.Spin());
        for (int i = pts.Count - 2; i >= 0; i--) steps.Add(new ScenarioStep.GoTo(pts[i].X - level.Spawn.X, pts[i].Y - level.Spawn.Y));
        steps.Add(new ScenarioStep.GoTo(0, 0));
        if (spins) steps.Add(new ScenarioStep.Spin());
        return steps.ToArray();
    }

    [Theory]
    [InlineData(6.0, 1.2, true)]
    [InlineData(10.0, 1.2, true)]
    [InlineData(10.0, 3.0, false)]
    [InlineData(16.0, 3.0, false)]
    [InlineData(10.0, 3.0, true)]
    [InlineData(16.0, 3.0, true)]
    public void LoopClosureBenchmark_report(double length, double spacing, bool spins)
    {
        if (Environment.GetEnvironmentVariable("SALTOPTO_LOOPS") != "1") return;
        BunkerLevel level = BunkerGenerator.Generate(7);
        ScenarioStep[] trip = Trip(level, length, spacing, spins);
        var game = new BaseStationParams { StanceFloor = true, SpinScan = true, PoseGraph = true };
        var robot = new Saltopto.Sim.Robots.HopperParams { AssistFacesTarget = true };
        var results = Enumerable.Range(0, LocalizationBenchmarkTests.Seeds).AsParallel()
            .Select(s => LocalizationScenario.Run($"trip-{length:F0}m-{spacing:F1}{(spins ? "-spins" : "")}", trip, s, game, robot)).OrderBy(r => r.Seed).ToList();
        _out.WriteLine($"{trip.Length} steps");
        _out.WriteLine(LocalizationBenchmarkTests.Report(results));
        _out.WriteLine(LocalizationBenchmarkTests.Summary(results));
        foreach (var r in results) _out.WriteLine($"seed {r.Seed}: {r.LoopNote}");
    }

    /// <summary>Back at the start after a trip without spins, the base station asks for a spin; the spin anchors the
    /// unit again (drift gone) and the request goes away.</summary>
    [Fact]
    public void Back_at_a_known_place_the_base_asks_for_a_spin_and_the_spin_removes_the_drift()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new Saltopto.Sim.World(level.Terrain);
        var h = world.AddHopper(new Saltopto.Sim.Robots.HopperParams { AssistFacesTarget = true }, new Rng(4243), level.Spawn, tofRng: new Rng(5151));
        var link = world.FitRadio(h, new Saltopto.Sim.Radio.LinkParams(), new Rng(778), level.Base);
        link.Ideal = true;
        var bs = new BaseStation(new BaseStationParams { StanceFloor = true, SpinScan = true, PoseGraph = true }, Saltopto.Base.Mapping.MapBounds.Bunker);
        link.Delivered = bs.Receive;
        link.CorrectionSource = () => bs.Correction;
        void Spin() { world.Run(1); h.Input.YawRate = 1.5; world.Run(2 * Math.PI / 1.5); h.Input.YawRate = 0; world.Run(1.5); }
        Spin(); // the first anchor at the start
        bool asked = false;
        foreach (ScenarioStep st in Trip(level, 10, 3.0, spins: false))
        {
            if (st is not ScenarioStep.GoTo g) continue;
            h.Assist.GoTo(level.Spawn + new Vec2(g.Dx, g.Dy), world.Time);
            double t0 = world.Time;
            while (h.Assist.State == Saltopto.Sim.Firmware.GoToState.Going && world.Time - t0 < 25) { world.Run(0.05); asked |= bs.SpinWanted; }
            world.Run(1.5);
            asked |= bs.SpinWanted;
        }
        Assert.False(h.Fallen);
        Assert.True(asked, "never asked for a spin on the way back");
        Spin();
        Assert.False(bs.SpinWanted);
        Vec3 e = h.Firmware.Estimator.Position, p = h.Position;
        Assert.True(MathUtil.Hypot(e.X - p.X, e.Y - p.Y) < 0.05, $"still {MathUtil.Hypot(e.X - p.X, e.Y - p.Y) * 100:F0} cm off");
    }
}
