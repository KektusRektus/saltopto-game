using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Walkers;

/// <summary>The quadruped's legs as limbs: joint limits, free legs that push on things, getting up after a fall,
/// climbing onto a box, rearing up against a wall, and the trot catching itself after a shove.</summary>
public class QuadrupedLimbTests
{
    private readonly ITestOutputHelper _out;
    public QuadrupedLimbTests(ITestOutputHelper o) => _out = o;

    private static Terrain Flat(Action<Terrain>? build = null)
    {
        var t = new Terrain(10, 0.05);
        build?.Invoke(t);
        t.BuildGrid();
        return t;
    }

    private static Quadruped Make(Terrain t) => new(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));

    private static double Tilt(Quadruped q) => Math.Acos(MathUtil.Clamp((Mat3.FromQuat(q.Attitude) * Vec3.UnitZ).Z, -1, 1)) / MathUtil.Deg;

    /// <summary>The longest hip-to-foot distance over all legs.</summary>
    private static double LongestLeg(Quadruped q)
    {
        Mat3 r = Mat3.FromQuat(q.Attitude);
        double m = 0;
        foreach (QuadrupedLeg l in q.Legs) m = Math.Max(m, (l.Foot - (q.Position + r * l.Hip)).Length);
        return m;
    }

    [Theory]
    [InlineData(90, 0)]
    [InlineData(-90, 0)]
    [InlineData(180, 0)]
    [InlineData(130, 0)]
    [InlineData(90, 40)]
    [InlineData(-90, 130)]
    [InlineData(175, -50)]
    [InlineData(130, 180)]
    public void A_toppled_walker_gets_back_up_and_its_legs_stay_legs(double rollDeg, double yawDeg)
    {
        // (whichever way it faces: the ground and its friction are the same in every direction)
        Terrain ground = Flat();
        var q = Make(ground);
        q.Topple(new Vec2(0, 0), Quat.FromAxisAngle(Vec3.UnitZ, yawDeg * MathUtil.Deg) * Quat.FromAxisAngle(Vec3.UnitX, rollDeg * MathUtil.Deg));
        Assert.True(q.Fallen);
        double longest = 0, t = 0, sunk = 0;
        while (q.Fallen && t < 6)
        {
            q.Step();
            t += Quadruped.Dt;
            longest = Math.Max(longest, LongestLeg(q));
            // a foot pressed into the ground stays on its surface (the leg gives)
            foreach (QuadrupedLeg l in q.Legs) sunk = Math.Max(sunk, ground.Contact(l.Foot)?.Depth ?? 0);
        }
        _out.WriteLine($"roll {rollDeg}: up after {t:F1} s, tilt {Tilt(q):F0}°, longest leg {longest:F3} m");
        Assert.False(q.Fallen, $"still down, tilt {Tilt(q):F0}°");
        Assert.Equal(1, q.Recoveries);
        Assert.True(longest < q.Params.MaxReach * 1.05, $"a leg stretched to {longest:F2} m");
        Assert.True(sunk < 0.005, $"a foot sank {sunk * 100:F1} cm into the ground");
        // and it walks on
        q.Input.Velocity = new Vec2(1, 0);
        q.Run(5);
        Assert.False(q.Fallen);
        Assert.True(Tilt(q) < 10);
    }

    [Fact]
    public void A_shove_that_tips_it_over_does_not_stretch_its_legs()
    {
        var q = Make(Flat());
        q.Run(1);
        q.Shove(new Vec3(0, 1.2, 0.5), new Vec3(25, 0, 0));
        double longest = 0;
        for (int i = 0; i < 3000; i++)
        {
            q.Step();
            longest = Math.Max(longest, LongestLeg(q));
        }
        _out.WriteLine($"fallen {q.Fallen} recoveries {q.Recoveries} longest leg {longest:F3}");
        Assert.True(longest < q.Params.MaxReach * 1.05, $"a leg stretched to {longest:F2} m");
    }

    [Fact]
    public void It_climbs_onto_a_box_front_feet_first()
    {
        // a long box 12 cm high, 30 cm ahead
        var t = Flat(t => t.AddBox(new Vec3(0.7, 0, 0.06), new Vec3(0.8, 0.8, 0.12), 0, "crate"));
        var q = Make(t);
        q.Run(1);
        q.Input.Velocity = new Vec2(1, 0);
        int first = -1;
        for (int i = 0; i < 2500 && q.Position.X < 0.75; i++)
        {
            q.Run(0.01);
            for (int k = 0; k < 4 && first < 0; k++)
                if (q.Legs[k].Phase == LegPhase.Stance && q.Legs[k].Foot.Z > 0.1) first = k;
        }
        q.Input.Velocity = new Vec2(0, 0);
        q.Run(3);
        _out.WriteLine($"x {q.Position.X:F2} z {q.Position.Z:F2} tilt {Tilt(q):F0}° first up {first} feet z " +
                       string.Join(" ", Array.ConvertAll(q.Legs, l => l.Foot.Z.ToString("F2"))));
        Assert.False(q.Fallen);
        Assert.True(first is 0 or 1, "a hind foot went up first");
        Assert.All(q.Legs, l => Assert.InRange(l.Foot.Z, 0.11, 0.13));
        Assert.True(Tilt(q) < 8);
    }

    [Fact]
    public void It_walks_off_a_box_too()
    {
        var t = Flat(t => t.AddBox(new Vec3(0, 0, 0.05), new Vec3(0.7, 0.8, 0.1), 0, "crate"));
        var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(0, 0));
        q.Run(1);
        q.Input.Velocity = new Vec2(1, 0);
        for (int i = 0; i < 2500 && q.Position.X < 0.6; i++) q.Run(0.01);
        q.Input.Velocity = new Vec2(0, 0);
        q.Run(3);
        _out.WriteLine($"x {q.Position.X:F2} tilt {Tilt(q):F0}°");
        Assert.False(q.Fallen);
        Assert.True(q.Position.X >= 0.6);
        Assert.All(q.Legs, l => Assert.InRange(l.Foot.Z, -0.01, 0.01));
    }

    [Fact]
    public void It_rears_up_against_a_wall_and_comes_back_down()
    {
        var t = Flat(t => t.AddBox(new Vec3(0.45, 0, 0.4), new Vec3(0.1, 1.2, 0.8), 0, "wall"));
        var q = Make(t);
        q.Run(1);
        double nose0 = q.Nose.Z;
        q.Input.RearUp = true;
        q.Run(8);
        _out.WriteLine($"rearing {q.Rearing}: nose {q.Nose.Z - nose0:+0.000} m, tilt {Tilt(q):F0}°, feet z " +
                       string.Join(" ", Array.ConvertAll(q.Legs, l => l.Foot.Z.ToString("F2"))));
        Assert.True(q.Rearing);
        Assert.False(q.Fallen);
        Assert.True(q.Nose.Z - nose0 > 0.07, "nose did not go up");
        Assert.True(q.Legs[0].Foot.Z > 0.2 && q.Legs[1].Foot.Z > 0.2, "front feet are not up on the wall");
        Assert.All(q.Legs, l => Assert.Equal(LegPhase.Stance, l.Phase));
        q.Input.RearUp = false;
        q.Run(6);
        Assert.False(q.Fallen);
        Assert.All(q.Legs, l => Assert.InRange(l.Foot.Z, -0.01, 0.01));
        Assert.True(Tilt(q) < 5);
    }

    [Fact]
    public void It_rears_up_onto_a_low_box_and_then_climbs_it()
    {
        var t = Flat(t => t.AddBox(new Vec3(0.7, 0, 0.075), new Vec3(0.8, 0.8, 0.15), 0, "crate"));
        var q = Make(t);
        q.Run(1);
        double nose0 = q.Nose.Z;
        q.Input.RearUp = true;
        q.Run(6);
        _out.WriteLine($"nose {q.Nose.Z - nose0:+0.000} m, feet z " + string.Join(" ", Array.ConvertAll(q.Legs, l => l.Foot.Z.ToString("F2"))));
        Assert.False(q.Fallen);
        Assert.True(q.Legs[0].Foot.Z > 0.14 && q.Legs[1].Foot.Z > 0.14, "front feet are not on the box");
        Assert.True(q.Legs[2].Foot.Z < 0.01 && q.Legs[3].Foot.Z < 0.01);
        Assert.True(q.Nose.Z - nose0 > 0.05);
        // walking on from there it climbs up
        q.Input.RearUp = false;
        q.Input.Velocity = new Vec2(1, 0);
        for (int i = 0; i < 2500 && q.Position.X < 0.75; i++) q.Run(0.01);
        q.Input.Velocity = new Vec2(0, 0);
        q.Run(3);
        _out.WriteLine($"climbed to x {q.Position.X:F2}, feet " + string.Join(" ", Array.ConvertAll(q.Legs, l => $"{l.Phase} z {l.Foot.Z:F2}")));
        Assert.False(q.Fallen);
        Assert.All(q.Legs, l => Assert.InRange(l.Foot.Z, 0.14, 0.16));
    }

    [Fact]
    public void A_trotting_walker_catches_a_sideways_shove()
    {
        var q = Make(Flat());
        q.Run(1);
        q.Input.Gait = WalkerGait.Trot;
        q.Input.Velocity = new Vec2(1, 0);
        q.Run(3);
        q.Shove(new Vec3(0, 0.35, 0), Vec3.Zero);
        double maxTilt = 0;
        for (int i = 0; i < 300; i++)
        {
            q.Run(0.01);
            maxTilt = Math.Max(maxTilt, Tilt(q));
        }
        _out.WriteLine($"after the shove: max tilt {maxTilt:F0}°, fallen {q.Fallen}, slips {q.FootSlips}");
        Assert.False(q.Fallen);
        Assert.True(maxTilt < 25);
    }

    [Theory]
    [InlineData(false, 0.3)]
    [InlineData(true, 0.9)]
    public void It_turns_on_the_spot_briskly(bool trot, double minRate)
    {
        var q = Make(Flat());
        q.Input.Gait = trot ? WalkerGait.Trot : WalkerGait.Crawl;
        q.Run(1);
        q.Input.TurnRate = 10; // (asks for more than it can: it turns at its limit)
        double turned = 0, prev = q.Attitude.Yaw;
        for (int i = 0; i < 6000; i++)
        {
            q.Step();
            double d = q.Attitude.Yaw - prev;
            turned += d > Math.PI ? d - 2 * Math.PI : d < -Math.PI ? d + 2 * Math.PI : d;
            prev = q.Attitude.Yaw;
        }
        _out.WriteLine($"trot {trot}: {turned / 6 / MathUtil.Deg:F0}°/s, slips {q.FootSlips}");
        Assert.False(q.Fallen);
        Assert.Equal(0, q.FootSlips);
        Assert.True(turned / 6 > minRate, $"turned only {turned / 6 / MathUtil.Deg:F0}°/s");
    }

    [Fact]
    public void The_trot_is_carried_by_the_body_mpc_and_the_crawl_by_the_hip_springs()
    {
        var q = Make(Flat());
        q.Input.Velocity = new Vec2(1, 0);
        q.Run(3);
        Assert.Equal(0, q.Mpc.Solves); // the crawl is quasi-static: the springs share the weight as its lean expects
        q.Input.Gait = WalkerGait.Trot;
        double maxTilt = 0;
        for (int i = 0; i < 100; i++)
        {
            q.Run(0.05);
            maxTilt = Math.Max(maxTilt, Math.Acos(Math.Clamp((Mat3.FromQuat(q.Attitude) * Vec3.UnitZ).Z, -1, 1)) / MathUtil.Deg);
        }
        double planEvery = 5.0 / q.Mpc.Solves;
        _out.WriteLine($"solves {q.Mpc.Solves} (every {planEvery * 1000:F0} ms), {q.Mpc.TotalIterations / (double)q.Mpc.Solves:F0} iterations each, " +
            $"last {q.Mpc.LastStatus}, speed {q.Velocity.X:F2} m/s, tilt {maxTilt:F1}°");
        Assert.False(q.Fallen);
        Assert.True(planEvery < 0.03, "the trot is not planned by the MPC");
        Assert.NotEqual(QpStatus.Failed, q.Mpc.LastStatus);
        Assert.True(maxTilt < 10, $"tilted {maxTilt:F1}°");
        Assert.True(q.Velocity.X > 0.5 * q.Params.TrotMaxSpeed, $"only {q.Velocity.X:F2} m/s");
    }

    [Fact]
    public void Crawling_up_the_fallen_slab_from_its_low_end_it_mostly_gets_to_the_top()
    {
        // the walker lab's fallen slab: tilted about 21°, its low edge a 9 cm lip over the floor. The climb is
        // sensitive to where exactly it starts, so this counts outcomes over nine starts instead of trusting one
        var t = Flat(t => t.AddBox(new Vec3(3.4, -0.9, 0.25), new Vec3(1.2, 0.9, 0.12), 0, "slab", 0.4, 0.35, 0.1));
        int top = 0, fell = 0;
        string runs = "";
        foreach (double dy in new[] { -0.15, 0, 0.15 })
            foreach (double dyaw in new[] { -0.1, 0, 0.1 })
            {
                var q = new Quadruped(new QuadrupedParams(), t, new TerrainFootholds(t), new Vec2(4.7, -0.9 + dy), Math.PI + dyaw);
                q.Input.Velocity = new Vec2(1, 0);
                double maxZ = 0;
                bool fallen = false;
                for (int k = 0; k < 300; k++)
                {
                    q.Run(0.1);
                    maxZ = Math.Max(maxZ, q.Position.Z);
                    fallen |= q.Fallen;
                }
                if (maxZ > 0.6) top++;
                if (fallen) fell++;
                runs += $" {(fallen ? "F" : maxZ > 0.6 ? "T" : "-")}";
            }
        _out.WriteLine($"top {top}, fell {fell}:{runs}");
        Assert.True(top >= 5, $"only {top} of 9 got up");
        Assert.True(fell <= 4, $"{fell} of 9 fell"); // (where it stands now; the slab is still hard: see DECISIONS)
    }

    [Fact]
    public void A_trotting_walker_stops_at_a_ledge_instead_of_running_off_it()
    {
        // on a 25 cm platform that ends at x = 0.8
        var q = Make(Flat(t => t.AddBox(new Vec3(-1.2, 0, 0.125), new Vec3(4, 2, 0.25), 0, "platform")));
        q.Input.Gait = WalkerGait.Trot;
        q.Input.Velocity = new Vec2(1, 0);
        q.Run(10);
        _out.WriteLine($"stopped at x {q.Position.X:F2}, nose {q.Nose.X:F2}");
        Assert.False(q.Fallen);
        Assert.True(q.Position.X > 0.3, "it did not trot up to the edge");
        Assert.True(q.Position.Z > 0.3, "it went over the edge");
    }

    [Fact]
    public void Footholds_keep_off_the_brink_of_a_ledge()
    {
        var t = Flat(t => t.AddBox(new Vec3(0, 0, 0.125), new Vec3(1, 1, 0.25), 0, "platform"));
        var f = new TerrainFootholds(t);
        Assert.Null(f.Choose(new Vec2(0.49, 0), Vec3.Zero));
        Assert.Null(f.Choose(new Vec2(0.52, 0), Vec3.Zero));
        Assert.NotNull(f.Choose(new Vec2(0.4, 0), Vec3.Zero));
        Assert.NotNull(f.Choose(new Vec2(0.6, 0), Vec3.Zero));
    }

    [Theory]
    [InlineData(15, false)]
    [InlineData(42, true)]
    public void Feet_on_a_tilted_slab_slip_only_when_it_is_steeper_than_friction_holds(double slopeDeg, bool slips)
    {
        // (friction 0.7 holds up to 35°: the friction cone is about the slab's face, not the vertical)
        var t = Flat(t => t.AddBox(new Vec3(0, 0, -0.5), new Vec3(3, 3, 1), 0, "slab", 0, slopeDeg * MathUtil.Deg, 0));
        var q = Make(t);
        bool slipped = false;
        for (int i = 0; i < 1000; i++)
        {
            q.Step();
            foreach (QuadrupedLeg l in q.Legs) slipped |= l.Slipping;
        }
        Assert.Equal(slips, slipped);
    }
}
