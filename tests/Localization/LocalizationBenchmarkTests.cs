using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Localization;

/// <summary>
/// Report of the localization benchmark. By default two seeds per mission (a smoke run); set the environment variable
/// <c>SALTOPTO_BENCH</c> to the number of seeds for a real measurement, e.g.
/// <c>$env:SALTOPTO_BENCH=8; dotnet test --filter LocalizationBenchmark --logger "console;verbosity=detailed"</c>.
/// </summary>
public class LocalizationBenchmarkTests
{
    private readonly ITestOutputHelper _out;
    public LocalizationBenchmarkTests(ITestOutputHelper output) => _out = output;

    internal static int Seeds => int.TryParse(Environment.GetEnvironmentVariable("SALTOPTO_BENCH"), out int n) && n > 0 ? n : 2;

    internal static string Report(IEnumerable<ScenarioResult> results)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.AppendLine("| mission | seed | steps | hops | max xy cm | final xy cm | max |z| cm | final z cm | max yaw deg | map med / p90 cm | matched | loops | fell |");
        sb.AppendLine("|---|---|---|---|---|---|---|---|---|---|---|---|---|");
        foreach (ScenarioResult r in results)
            sb.AppendLine(string.Format(ci, "| {0} | {1} | {2}/{3} | {4} | {5:F1} | {6:F1} | {7:F1} | {8:F1} | {9:F2} | {10:F1} / {11:F1} | {12}/{13} | {14} | {15} |",
                r.Name, r.Seed, r.StepsDone, r.Steps, r.Errors.Count > 0 ? r.Errors[^1].Hops : 0, r.MaxXy * 100, r.FinalXy * 100, r.MaxZ * 100,
                r.FinalZ * 100, r.MaxYaw, r.MapMedian * 100, r.MapP90 * 100, r.Accepted, r.Runs, r.Loops, r.Fallen ? "yes" : ""));
        return sb.ToString();
    }

    internal static string Summary(IEnumerable<ScenarioResult> results)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        foreach (var g in results.GroupBy(r => r.Name))
        {
            var ok = g.Where(r => r.Errors.Count > 0).ToList();
            double Med(Func<ScenarioResult, double> f) { var v = ok.Select(f).OrderBy(x => x).ToList(); return v.Count == 0 ? double.NaN : v[v.Count / 2]; }
            sb.AppendLine(string.Format(ci, "{0}: median of runs: max xy {1:F1} cm, final xy {2:F1} cm, max |z| {3:F1} cm, max yaw {4:F2} deg, map p90 {5:F1} cm; worst |z| {8:F1} cm; fell {6}/{7}",
                g.Key, Med(r => r.MaxXy) * 100, Med(r => r.FinalXy) * 100, Med(r => r.MaxZ) * 100, Med(r => r.MaxYaw), Med(r => r.MapP90) * 100,
                g.Count(r => r.Fallen), g.Count(), ok.Count == 0 ? double.NaN : ok.Max(r => r.MaxZ) * 100));
        }
        return sb.ToString();
    }

    internal static List<ScenarioResult> RunAll(Saltopto.Base.BaseStationParams? p = null, Saltopto.Sim.Robots.HopperParams? robot = null)
    {
        var jobs = LocalizationScenario.Missions.SelectMany(m => Enumerable.Range(0, Seeds).Select(s => (m.Name, m.Steps, s))).ToList();
        var results = new ScenarioResult[jobs.Count];
        Parallel.For(0, jobs.Count, i => results[i] = LocalizationScenario.Run(jobs[i].Name, jobs[i].Steps, jobs[i].s, p, robot));
        return results.ToList();
    }

    /// <summary>The variants measured: the reference matcher, then each improvement on top (docs/LOCALIZATION.md).</summary>
    public static TheoryData<string> Variants => new() { "reference", "stance-floor", "spin-scan", "pose-graph", "face-target" };

    internal static Saltopto.Sim.Robots.HopperParams? Robot(string variant) =>
        variant == "face-target" ? new Saltopto.Sim.Robots.HopperParams { AssistFacesTarget = true } : null;

    internal static Saltopto.Base.BaseStationParams Params(string variant) => variant switch
    {
        "reference" => new(),
        "stance-floor" => new() { StanceFloor = true },
        "spin-scan" => new() { StanceFloor = true, SpinScan = true },
        "pose-graph" or "face-target" => new() { StanceFloor = true, SpinScan = true, PoseGraph = true },
        _ => throw new ArgumentException(variant),
    };

    [Theory]
    [MemberData(nameof(Variants))]
    public void LocalizationBenchmark_report(string variant)
    {
        List<ScenarioResult> results = RunAll(Params(variant), Robot(variant));
        _out.WriteLine(variant);
        _out.WriteLine(Report(results));
        _out.WriteLine(Summary(results));
        Assert.All(results, r => Assert.True(r.StepsDone > 0 || r.Fallen, $"{r.Name} seed {r.Seed}: no step measured"));
    }
}
