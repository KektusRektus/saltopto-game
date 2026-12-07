using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Levels;

public class PropTests
{
    private readonly ITestOutputHelper _out;
    public PropTests(ITestOutputHelper o) { _out = o; }

    private const double Dt = 1e-3;

    private static Terrain Flat(Func<double, double, double>? h = null)
    {
        var t = new Terrain(10, 0.025);
        if (h != null)
            for (int iy = 0; iy < t.N; iy++)
                for (int ix = 0; ix < t.N; ix++)
                    t.Heights[t.Index(ix, iy)] = (float)h(t.Origin + ix * t.Resolution, t.Origin + iy * t.Resolution);
        t.BuildGrid();
        return t;
    }

    private static void Run(PropWorld w, double seconds, Action? each = null)
    {
        for (double t = 0; t < seconds - 1e-9; t += Dt)
        {
            each?.Invoke();
            w.Step(Dt);
        }
    }

    [Fact]
    public void Things_left_alone_stay_put()
    {
        var w = new PropWorld(Flat());
        int c = w.AddCrate(new Vec2(0, 0), new Vec3(0.3, 0.2, 0.15), 0.8, 0.3);
        int s = w.AddStone(new Vec2(1, 0), 0.05, 0.4);
        Run(w, 5);
        Assert.Equal(0, w.Props[c].Position.X, 6);
        Assert.Equal(0.075, w.Props[c].Position.Z, 6);
        Assert.Equal(1, w.Props[s].Position.X, 6);
        Assert.Equal(0.05, w.Props[s].Position.Z, 6);
    }

    [Fact]
    public void A_crate_slides_only_when_pushed_past_its_friction_and_stops_again()
    {
        var w = new PropWorld(Flat());
        int c = w.AddCrate(new Vec2(0, 0), new Vec3(0.3, 0.2, 0.15), 0.8);
        LooseObject p = w.Props[c];
        // friction 0.5 · 0.8 kg · g ≈ 3.9 N
        Run(w, 1, () => w.Push(c, p.Position, new Vec3(3, 0, 0)));
        Assert.Equal(0, p.Position.X, 6);
        Run(w, 1, () => w.Push(c, p.Position, new Vec3(6, 0, 0)));
        double x1 = p.Position.X;
        _out.WriteLine($"pushed 1 s with 6 N: {x1:F3} m");
        Assert.InRange(x1, 0.5 * 0.5 * (6 - 3.92) / 0.8 * 0.9, 0.5 * (6 - 3.92) / 0.8 * 1.1);
        Run(w, 2);
        Assert.Equal(0, p.Velocity.Length, 6);
        Assert.True(p.Position.X > x1);
    }

    [Fact]
    public void A_stone_rolls_down_a_slope_and_one_pressed_off_its_top_rolls_away()
    {
        var w = new PropWorld(Flat((x, y) => x > 0 ? -0.2 * x : 0)); // 11° down toward +x
        int s = w.AddStone(new Vec2(0.5, 0), 0.05, 0.4);
        Run(w, 1);
        LooseObject p = w.Props[s];
        _out.WriteLine($"on the slope after 1 s: x {p.Position.X:F2} v {p.Velocity.X:F2}");
        // a solid sphere rolls down with 5/7 g sinα
        Assert.InRange(p.Position.X - 0.5, 0.5 * 5.0 / 7 * 9.81 * 0.196 * 0.8, 0.5 * 5.0 / 7 * 9.81 * 0.196 * 1.05);

        var w2 = new PropWorld(Flat());
        int s2 = w2.AddStone(new Vec2(0, 0), 0.05, 0.4);
        LooseObject q = w2.Props[s2];
        // a foot pressing down 2 cm off the top (toward -x) tips it like a lever: it rolls toward -x
        Run(w2, 0.3, () => w2.Push(s2, q.Position + new Vec3(-0.02, 0, 0.046), new Vec3(0, 0, -6)));
        _out.WriteLine($"pressed off-centre: x {q.Position.X:F3}");
        Assert.True(q.Position.X < -0.05);
        // pressed straight down on its top it stays
        var w3 = new PropWorld(Flat());
        int s3 = w3.AddStone(new Vec2(0, 0), 0.05, 0.4);
        Run(w3, 0.3, () => w3.Push(s3, w3.Props[s3].Position + new Vec3(0, 0, 0.05), new Vec3(0, 0, -6)));
        Assert.Equal(0, w3.Props[s3].Position.X, 6);
    }

    [Fact]
    public void Walls_stop_them_and_holes_swallow_them()
    {
        var t = new Terrain(10, 0.025);
        for (int iy = 0; iy < t.N; iy++)
            for (int ix = 0; ix < t.N; ix++)
                if (t.Origin + ix * t.Resolution > 1) t.Heights[t.Index(ix, iy)] = -0.5f;
        t.AddAabb(-1.2, -2, 0, -1.0, 2, 1, Materials.Concrete, "wall");
        t.BuildGrid();
        var w = new PropWorld(t);
        int a = w.AddStone(new Vec2(-0.5, 0), 0.05, 0.4), b = w.AddCrate(new Vec2(0.5, 0), new Vec3(0.2, 0.2, 0.1), 0.5);
        Run(w, 0.2, () => w.Push(a, w.Props[a].Position, new Vec3(-4, 0, 0))); // flick the stone at the wall
        Run(w, 2, () => w.Push(b, w.Props[b].Position, new Vec3(4, 0, 0)));
        _out.WriteLine($"stone x {w.Props[a].Position.X:F3}, crate {w.Props[b].Position.X:F2} {w.Props[b].Position.Z:F2}");
        Assert.True(w.Props[a].Position.X > -1.0 + 0.05 - 0.021, "rolled into the wall");
        Assert.True(w.Props[b].Position.Z < -0.3, "crate did not fall into the hole");
    }

    // ---------------------------------------------------------------- with the walker

    private static void Walk(Quadruped q, PropWorld w, double seconds)
    {
        for (double t = 0; t < seconds - 1e-9; t += Quadruped.Dt)
        {
            q.Step();
            w.Step(Quadruped.Dt);
        }
    }

    [Fact]
    public void The_walker_shoves_a_light_crate_ahead_of_it()
    {
        var w = new PropWorld(Flat());
        int c = w.AddCrate(new Vec2(0.35, 0), new Vec3(0.25, 0.35, 0.3), 0.3); // taller than the walker's belly
        var q = new Quadruped(new QuadrupedParams(), w, new TerrainFootholds(w), new Vec2(0, 0));
        Walk(q, w, 1);
        q.Input.Velocity = new Vec2(0.1, 0);
        Walk(q, w, 20);
        _out.WriteLine($"walker x {q.Position.X:F2}, crate x {w.Props[c].Position.X:F2}, fallen {q.Fallen}");
        Assert.False(q.Fallen);
        Assert.True(w.Props[c].Position.X > 0.6, "did not push the crate");
        Assert.True(w.Props[c].Position.X - q.Position.X > 0.15, "walked through it");
    }

    [Fact]
    public void The_walker_steps_up_onto_a_low_crate()
    {
        var w = new PropWorld(Flat());
        w.AddCrate(new Vec2(0.6, 0), new Vec3(0.5, 0.6, 0.06), 8); // heavy and flat: a platform
        var q = new Quadruped(new QuadrupedParams(), w, new TerrainFootholds(w), new Vec2(0, 0));
        Walk(q, w, 1);
        q.Input.Velocity = new Vec2(0.1, 0);
        bool onTop = false;
        for (int i = 0; i < 300 && !q.Fallen; i++)
        {
            Walk(q, w, 0.1);
            onTop |= Array.TrueForAll(q.Legs, l => l.OnProp);
        }
        _out.WriteLine($"walker x {q.Position.X:F2} z {q.Position.Z:F2}, all four on it once: {onTop}");
        Assert.False(q.Fallen);
        Assert.True(onTop);
    }

    [Fact]
    public void A_stone_underfoot_can_roll_away()
    {
        // a row of small stones where the left feet will come down
        var w = new PropWorld(Flat());
        for (int k = 0; k < 12; k++) w.AddStone(new Vec2(0.15 + k * 0.06, 0.11 + 0.01 * (k % 3)), 0.03, 0.15);
        var q = new Quadruped(new QuadrupedParams(), w, new TerrainFootholds(w), new Vec2(0, 0));
        Walk(q, w, 1);
        q.Input.Velocity = new Vec2(0.1, 0);
        int onStone = 0;
        for (int i = 0; i < 200; i++)
        {
            Walk(q, w, 0.1);
            foreach (QuadrupedLeg l in q.Legs) if (l.OnProp) onStone++;
        }
        double moved = 0;
        foreach (LooseObject p in w.Props) moved = Math.Max(moved, p.Position.Y - 0.11);
        _out.WriteLine($"walker x {q.Position.X:F2} fallen {q.Fallen}; feet on stones {onStone} ticks, slips {q.FootSlips}, a stone moved {moved:F3} m");
        Assert.True(onStone > 0, "never stood on a stone");
        Assert.True(q.FootSlips > 0 || moved > 0.02, "no stone ever moved");
    }
}
