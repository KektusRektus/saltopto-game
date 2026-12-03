using System.Diagnostics;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Performance;

/// <summary>
/// Budget (docs/ARCHITECTURE.md): one robot &lt; 2 ms per 60 Hz frame, i.e. 333 physics ticks in 2 ms, i.e. at least
/// 166 667 ticks per second. Measured while hopping (contacts, winch, flight).
/// The budget is about a player's machine. Shared CI runners (GitHub sets CI=true) are about half as fast and noisy,
/// so there only a coarse regression guard applies (DECISIONS.md).
/// </summary>
[Collection(Name)]
public class HopperBenchmarkTests
{
    /// <summary>Runs on its own, after the parallel tests: other tests on the same cores would halve the numbers.</summary>
    [CollectionDefinition(Name, DisableParallelization = true)]
    public sealed class Serial { }
    public const string Name = "Performance (serial)";

    private const double BudgetTicksPerSecond = 1.0 / 60 / World.Dt / 2e-3; // 166 667
    private const double CiGuardTicksPerSecond = 3 / World.Dt; // 3x real time = 60 000
    private static bool OnCi => System.Environment.GetEnvironmentVariable("CI") == "true";
    private readonly ITestOutputHelper _out;
    public HopperBenchmarkTests(ITestOutputHelper output) => _out = output;

    private static double Measure(int robots, double seconds)
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        for (int i = 0; i < robots; i++)
        {
            Hopper h = world.AddHopper(new HopperParams(), new Rng(100 + i), new Vec2(level.Spawn.X + 0.3 * i, level.Spawn.Y));
            h.Input.Stick = new Vec2(0.6, 0);
        }
        world.Run(0.5); // warm up the JIT
        var sw = Stopwatch.StartNew();
        world.Run(seconds);
        sw.Stop();
        return seconds / World.Dt / sw.Elapsed.TotalSeconds;
    }

    [Fact]
    public void One_hopper_runs_within_the_frame_budget()
    {
        double ticks = Measure(1, 4);
        double required = OnCi ? CiGuardTicksPerSecond : BudgetTicksPerSecond;
        _out.WriteLine($"1 robot: {ticks:F0} ticks/s = {ticks * World.Dt:F1}x real time (budget {BudgetTicksPerSecond:F0}" +
                       (OnCi ? $", CI guard {CiGuardTicksPerSecond:F0})" : ")"));
        Assert.True(ticks > required, $"{ticks:F0} ticks/s is below {required:F0}");
    }

    [Fact]
    public void Four_hoppers_run_faster_than_real_time()
    {
        double ticks = Measure(4, 2);
        _out.WriteLine($"4 robots: {ticks:F0} world ticks/s = {ticks * World.Dt:F1}x real time");
        Assert.True(ticks * World.Dt > 1, "four robots must at least keep up with real time");
    }
}
