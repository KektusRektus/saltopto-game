using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Walkers;

/// <summary>The quadruped: stands on its leg springs, walks and turns with a crawl gait, steps up, and falls into a
/// pit it is allowed to step into but waits at the edge of one it is told about.</summary>
public class QuadrupedTests
{
    private readonly ITestOutputHelper _out;
    public QuadrupedTests(ITestOutputHelper o) => _out = o;

    private static Terrain Flat()
    {
        var t = new Terrain(10, 0.05);
        t.BuildGrid();
        return t;
    }

    private static double Tilt(Quadruped q) => Math.Acos(MathUtil.Clamp((Mat3.FromQuat(q.Attitude) * Vec3.UnitZ).Z, -1, 1)) / MathUtil.Deg;

    private void Log(Quadruped q, string what) =>
        _out.WriteLine($"{what}: pos {q.Position.X:F3} {q.Position.Y:F3} {q.Position.Z:F3} tilt {Tilt(q):F1}° yaw {q.Attitude.Yaw / MathUtil.Deg:F0}° steps {q.Steps} fallen {q.Fallen} stalled {q.Stalled}");

    [Fact]
    public void It_stands_level_at_its_height()
    {
        var t = Flat();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));
        q.Run(3);
        Log(q, "stand");
        double hipZ = q.Position.Z + q.Params.Hip.Z;
        Assert.InRange(hipZ, q.Params.StandHeight - 0.02, q.Params.StandHeight + 0.02);
        Assert.True(Tilt(q) < 2);
        Assert.True(q.Velocity.Length < 0.01);
    }

    [Fact]
    public void It_walks_forward_and_turns()
    {
        var t = Flat();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(-2, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(0.1, 0);
        double maxTilt = 0;
        for (int i = 0; i < 150; i++)
        {
            q.Run(0.1);
            maxTilt = Math.Max(maxTilt, Tilt(q));
        }
        Log(q, "walk 15 s");
        Assert.False(q.Fallen);
        Assert.True(q.Position.X - -2 > 0.8, $"walked {q.Position.X + 2:F2} m");
        Assert.True(Math.Abs(q.Position.Y) < 0.2);
        Assert.True(maxTilt < 12, $"tilted {maxTilt:F1}°");
        q.Input.Velocity = new Vec2(0, 0);
        q.Input.TurnRate = 0.3;
        q.Run(10);
        Log(q, "turn 10 s");
        Assert.False(q.Fallen);
        Assert.True(Math.Abs(q.Attitude.Yaw) > 1.2, $"turned {q.Attitude.Yaw / MathUtil.Deg:F0}°");
        q.Input.TurnRate = 0;
        q.Run(4);
        Assert.True(q.Velocity.Length < 0.03);
    }

    [Theory]
    [InlineData(0.12, 0, 0)]
    [InlineData(-0.1, 0, 0)]
    [InlineData(0, 0.12, 0)]
    [InlineData(0.08, 0.08, 0)]
    [InlineData(0.1, 0, 0.2)]
    [InlineData(0, 0, -0.25)]
    public void It_keeps_its_feet_whichever_way_it_walks(double vx, double vy, double wz)
    {
        var t = Flat();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(vx, vy);
        q.Input.TurnRate = wz;
        double maxTilt = 0;
        for (int i = 0; i < 200; i++)
        {
            q.Run(0.1);
            maxTilt = Math.Max(maxTilt, Tilt(q));
        }
        Log(q, $"walk {vx} {vy} {wz}");
        Assert.False(q.Fallen);
        Assert.True(maxTilt < 15, $"tilted {maxTilt:F1}°");
        Assert.True(q.Steps > 8, $"only {q.Steps} steps");
    }

    [Theory]
    [InlineData(1, 0, 0)]
    [InlineData(-1, 0, 0)]
    [InlineData(0, 1, 0)]
    [InlineData(0.7, 0.7, 0)]
    [InlineData(1, 0, 0.25)]
    [InlineData(0, 0, 0.25)]
    public void It_trots_smoothly_whichever_way(double vx, double vy, double wz)
    {
        var t = Flat();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));
        q.Run(1);
        q.Input.Gait = WalkerGait.Trot;
        q.Input.Velocity = new Vec2(vx, vy) * q.Params.TrotMaxSpeed;
        q.Input.TurnRate = wz;
        double maxTilt = 0;
        for (int i = 0; i < 200; i++)
        {
            q.Run(0.05);
            maxTilt = Math.Max(maxTilt, Tilt(q));
        }
        Log(q, $"trot {vx} {vy} {wz}");
        Assert.Equal(WalkerGait.Trot, q.Gait);
        Assert.False(q.Fallen);
        Assert.True(maxTilt < 10, $"tilted {maxTilt:F1}°");
        // (sideways it walks at 0.6 of the speed)
        double expect = 10 * Math.Sqrt(vx * vx + 0.36 * vy * vy) * q.Params.TrotMaxSpeed;
        double went = new Vec2(q.Position.X, q.Position.Y).Length;
        if (wz == 0) Assert.True(went > 0.8 * expect, $"went {went:F2} m of {expect:F2}");
        else Assert.True(Math.Abs(q.Attitude.Yaw) > 0.3 || q.Steps > 20, "did not turn");
        // and it comes to rest on all four
        q.Input.Velocity = new Vec2(0, 0);
        q.Input.TurnRate = 0;
        q.Run(3);
        Assert.True(q.Velocity.Length < 0.02);
        Assert.All(q.Legs, l => Assert.Equal(LegPhase.Stance, l.Phase));
    }

    [Fact]
    public void A_trot_is_much_faster_than_a_crawl()
    {
        double Walk(WalkerGait g)
        {
            var t = Flat();
            var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(-3, 0));
            q.Run(1);
            q.Input.Gait = g;
            q.Input.Velocity = new Vec2(1, 0);
            q.Run(10);
            return q.Position.X + 3;
        }
        double crawl = Walk(WalkerGait.Crawl), trot = Walk(WalkerGait.Trot);
        _out.WriteLine($"10 s: crawl {crawl:F2} m, trot {trot:F2} m");
        Assert.True(trot > 2 * crawl);
    }

    [Fact]
    public void It_sits_up_to_look_higher_and_stands_again()
    {
        var t = Flat();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));
        q.Run(1);
        double nose0 = q.Nose.Z;
        q.Input.SitUp = true;
        q.Input.Velocity = new Vec2(0.1, 0); // ignored while sitting
        q.Run(3);
        var up = Mat3.FromQuat(q.Attitude) * Vec3.UnitX;
        double pitch = Math.Asin(up.Z) / MathUtil.Deg;
        _out.WriteLine($"sit: nose {nose0:F3} -> {q.Nose.Z:F3} m, pitch {pitch:F1}°, x {q.Position.X:F3}");
        Assert.False(q.Fallen);
        Assert.Equal(1.0, q.SitAmount, 3);
        Assert.InRange(pitch, 20, 30);
        Assert.True(q.Nose.Z > nose0 + 0.05, "nose did not rise");
        Assert.True(Math.Abs(q.Position.X) < 0.05, "walked while sitting");
        Assert.All(q.Legs, l => Assert.Equal(LegPhase.Stance, l.Phase));
        q.Input.SitUp = false;
        q.Run(3);
        Assert.Equal(0.0, q.SitAmount, 3);
        Assert.True(Tilt(q) < 2);
        Assert.True(q.Position.X > 0.05, "did not walk on after standing up");
    }

    [Fact]
    public void It_steps_onto_a_low_ledge()
    {
        var t = new Terrain(10, 0.05);
        for (int iy = 0; iy < t.N; iy++)
            for (int ix = 0; ix < t.N; ix++)
                if (t.Origin + ix * t.Resolution > 0) t.Heights[t.Index(ix, iy)] = 0.05f;
        t.BuildGrid();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(-1, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(0.1, 0);
        q.Run(25);
        Log(q, "ledge");
        Assert.False(q.Fallen);
        Assert.True(q.Position.X > 0.6, $"at {q.Position.X:F2}");
    }

    private static (Terrain, Func<Vec2, bool>) WithPit()
    {
        var t = new Terrain(10, 0.05);
        for (int iy = 0; iy < t.N; iy++)
            for (int ix = 0; ix < t.N; ix++)
            {
                double x = t.Origin + ix * t.Resolution, y = t.Origin + iy * t.Resolution;
                if (x > 0 && x < 1 && Math.Abs(y) < 0.6) t.Heights[t.Index(ix, iy)] = -0.6f;
            }
        t.BuildGrid();
        return (t, p => p.X > -0.05 && p.X < 1.05 && Math.Abs(p.Y) < 0.65);
    }

    [Fact]
    public void Stepping_anywhere_it_falls_into_a_pit()
    {
        var (t, _) = WithPit();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(-0.8, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(0.1, 0);
        q.Run(25);
        Log(q, "blind");
        Assert.True(q.Trapped || q.Fallen || q.Stalled, "walked over a pit");
    }

    [Fact]
    public void Told_about_the_pit_it_waits_at_the_edge()
    {
        var (t, pit) = WithPit();
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t, pit), new Vec2(-0.8, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(0.1, 0);
        q.Run(25);
        Log(q, "careful");
        Assert.False(q.Trapped);
        Assert.False(q.Fallen);
        Assert.True(q.Stalled);
        Assert.True(q.Position.X < 0);
    }
}
