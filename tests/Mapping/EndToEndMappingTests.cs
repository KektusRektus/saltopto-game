using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Mapping;

/// <summary>The whole chain: robot hops with its dToF, packets cross the radio, the base station maps and sends its
/// correction back, the robot applies it while standing. Wired the way the game wires it.</summary>
public class EndToEndMappingTests
{
    private readonly ITestOutputHelper _out;
    public EndToEndMappingTests(ITestOutputHelper output) => _out = output;

    [Fact]
    public void Hopping_around_the_start_room_builds_a_map_close_to_the_truth()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        var bs = new BaseStation(new BaseStationParams(), MapBounds.Bunker);
        link.Delivered = bs.Receive;
        link.CorrectionSource = () => bs.Correction;

        Vec2[] targets = { level.Spawn + new Vec2(0, 1.5), level.Spawn + new Vec2(1.0, 1.5), level.Spawn };
        foreach (Vec2 t in targets)
        {
            h.Assist.GoTo(t, world.Time);
            for (int i = 0; i < 400 && h.Assist.State == GoToState.Going; i++) world.Run(0.05);
            world.Run(1.5);
        }

        var err = BaseStationPropertyTests.TruthError(bs.Map, level.Terrain);
        _out.WriteLine($"t={world.Time:F1} s, {bs.FramesReceived} frames, link lost {link.Lost}, {bs.Map.Count} cells, {bs.Map.TriangleCount} triangles; " +
                       $"matcher {bs.Matcher.Accepted}/{bs.Matcher.Runs} accepted, correction {bs.Correction}; robot applied {h.CorrectionsApplied}; " +
                       $"truth error median {err.Median:F3} m, p90 {err.P90:F3} m ({err.N} cells)");
        var dzs = new System.Collections.Generic.List<double>();
        for (int s = 0; s < bs.Map.Count; s++)
            if (bs.Map.Show(s) && bs.Map.NormalAt(s) is Vec3 n && System.Math.Abs(n.Z) > 0.95)
            { Vec3 q = bs.Map.DisplayPosition(s); dzs.Add(q.Z - level.Terrain.Height(q.X, q.Y)); }
        dzs.Sort();
        _out.WriteLine($"floor cells {dzs.Count}: z - truth median {dzs[dzs.Count / 2]:F3} m, p10 {dzs[dzs.Count / 10]:F3}, p90 {dzs[dzs.Count * 9 / 10]:F3}; est z {h.Firmware.Estimator.Position.Z:F3} true z {h.Position.Z:F3}");
        Assert.True(bs.FramesReceived > 100);
        Assert.True(bs.Map.Count > 300);
        Assert.True(bs.Matcher.Runs > 10);
        Assert.True(err.N > 200);
        // Measured 2026-12-03: median 0.040 m, p90 0.072 m; the floor sits ~4 cm high because the robot's height
        // estimate climbs ~5 cm per hop (inherited from the reference estimator) and the map anchors to it (DECISIONS.md).
        Assert.True(err.Median < 0.06, $"median {err.Median}");
        Assert.True(err.P90 < 0.12, $"p90 {err.P90}");
        Assert.True(System.Math.Abs(dzs[dzs.Count / 2]) < 0.06, $"floor offset {dzs[dzs.Count / 2]}");
    }
}
