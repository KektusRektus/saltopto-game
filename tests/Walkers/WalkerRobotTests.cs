using System;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots.Walkers;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Walkers;

/// <summary>The walker as a unit: its Kalman filter (IMU, leg odometry, the base's SLAM correction), and the world
/// running its dToF, camera, radio, strobe and the creatures' hearing.</summary>
public class WalkerRobotTests
{
    private readonly ITestOutputHelper _out;
    public WalkerRobotTests(ITestOutputHelper output) => _out = output;

    private static Terrain Flat()
    {
        var t = new Terrain(12, 0.05);
        t.BuildGrid();
        return t;
    }

    private static double Run(WalkerRobot w, double seconds, double t0 = 0)
    {
        int n = (int)Math.Round(seconds / WalkerRobot.Dt);
        double t = t0;
        for (int i = 0; i < n; i++) { w.Step(t); t += WalkerRobot.Dt; }
        return t;
    }

    private static double YawError(WalkerRobot w) => Math.Abs(Math.IEEERemainder(w.Estimator.Attitude.Yaw - w.Attitude.Yaw, 2 * Math.PI));

    [Fact]
    public void Standing_still_the_filter_holds_the_pose()
    {
        var w = new WalkerRobot(new WalkerParams(), Flat(), new Rng(11), new Vec2(0, 0));
        Run(w, 20);
        double e = (w.Estimator.Position - w.Position).Length;
        var (r, p, _) = w.Estimator.Attitude.ToEuler();
        var (rt, pt, _) = w.Attitude.ToEuler();
        _out.WriteLine($"after 20 s standing: {e * 100:F1} cm, tilt error {Math.Abs(r - rt) / MathUtil.Deg:F2}/{Math.Abs(p - pt) / MathUtil.Deg:F2} deg, yaw {YawError(w) / MathUtil.Deg:F2} deg");
        Assert.True(e < 0.03, $"drifted {e * 100:F1} cm standing still");
        Assert.True(Math.Abs(r - rt) < 1 * MathUtil.Deg && Math.Abs(p - pt) < 1 * MathUtil.Deg);
        Assert.True(w.Estimator.LegUpdates > 1000);
    }

    [Theory]
    [InlineData(WalkerGait.Crawl, 0.12)]
    [InlineData(WalkerGait.Trot, 0.35)]
    public void Walking_the_leg_odometry_keeps_the_drift_small(WalkerGait gait, double speed)
    {
        var w = new WalkerRobot(new WalkerParams(), Flat(), new Rng(12), new Vec2(-3, -3), 0);
        double t = Run(w, 1);
        w.Input.Gait = gait;
        w.Input.Velocity = new Vec2(speed, 0);
        w.Input.TurnRate = 0.1;
        Run(w, 20, t);
        Vec3 start = new(-3, -3, 0);
        double travelled = Math.Sqrt((w.Position.X - start.X) * (w.Position.X - start.X) + (w.Position.Y - start.Y) * (w.Position.Y - start.Y));
        double e = MathUtil.Hypot(w.Estimator.Position.X - w.Position.X, w.Estimator.Position.Y - w.Position.Y);
        _out.WriteLine($"{gait}: {travelled:F2} m from the start, estimate off by {e * 100:F1} cm ({e / travelled * 100:F1} %), yaw {YawError(w) / MathUtil.Deg:F2} deg, fallen {w.Fallen}");
        Assert.False(w.Fallen);
        Assert.True(travelled > speed * 20 * 0.4, $"only {travelled:F2} m");
        Assert.True(e < 0.08 * travelled + 0.03, $"odometry off by {e * 100:F1} cm after {travelled:F2} m");
        Assert.True(YawError(w) < 3 * MathUtil.Deg);
    }

    [Fact]
    public void A_slam_correction_pulls_the_estimate_and_keeps_the_raw_odometry_continuous()
    {
        var w = new WalkerRobot(new WalkerParams(), Flat(), new Rng(13), new Vec2(-3, -1), 0);
        double t = Run(w, 1);
        w.Input.Gait = WalkerGait.Trot;
        w.Input.Velocity = new Vec2(0.3, 0);
        t = Run(w, 10, t);
        w.Input.Velocity = new Vec2(0, 0);
        t = Run(w, 1, t);
        double sigma = w.Estimator.PositionSigma;
        // after a few metres the base says the robot is 20 cm east of and 3 degrees turned from where it thinks
        var est = w.Estimator;
        var m = new MapCorrection(new Vec3(0.2, 0, 0), 3 * MathUtil.Deg);
        var (raw0, rawQ0) = Matcher.Raw(est.Position, est.Attitude, w.AppliedCorrection);
        var (target, _) = Matcher.Apply(m.Translation, m.Theta, est.Position, est.Attitude, w.AppliedCorrection);
        Vec3 before = est.Position;
        w.ReceiveCorrection(m);
        w.Step(t);
        var (raw1, rawQ1) = Matcher.Raw(est.Position, est.Attitude, w.AppliedCorrection);
        double moved = (est.Position - before).Length, wanted = (target - before).Length;
        _out.WriteLine($"filter sigma {sigma * 100:F1} cm; moved {moved * 100:F1} of {wanted * 100:F1} cm; raw odometry jumped {(raw1 - raw0).Length * 1000:F2} mm, " +
                       $"{Math.Abs(Math.IEEERemainder(rawQ1.Yaw - rawQ0.Yaw, 2 * Math.PI)) / MathUtil.Deg:F3} deg; applied {w.AppliedCorrection}");
        Assert.Equal(1, w.CorrectionsApplied);
        Assert.True(moved > 0.3 * wanted && moved <= wanted * 1.05, "a Kalman update: part of the way, weighed by the uncertainties");
        Assert.True((raw1 - raw0).Length < 0.002, "the base's raw odometry must not jump with a correction");
        Assert.True(Math.Abs(Math.IEEERemainder(rawQ1.Yaw - rawQ0.Yaw, 2 * Math.PI)) < 0.05 * MathUtil.Deg);
        // the same correction again and again: the estimate converges on the base's view
        for (int i = 0; i < 30; i++) { w.ReceiveCorrection(m); t = Run(w, 0.5, t); }
        var (now, nowQ) = Matcher.Apply(m.Translation, m.Theta, est.Position, est.Attitude, w.AppliedCorrection);
        double dyaw = Math.Abs(Math.IEEERemainder(nowQ.Yaw - est.Attitude.Yaw, 2 * Math.PI));
        _out.WriteLine($"after 30 more: {(now - est.Position).Length * 100:F2} cm, {dyaw / MathUtil.Deg:F2} deg from the base's view");
        Assert.True((now - est.Position).Length < 0.01, $"still {(now - est.Position).Length * 100:F1} cm from the base's view");
        Assert.True(dyaw < 0.5 * MathUtil.Deg);
    }

    [Fact]
    public void In_the_world_it_sends_frames_and_stills_over_its_radio_and_fires_the_strobe()
    {
        var world = new World(Flat());
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(14), new Vec2(0, 0), 0, tofRng: new Rng(15), cameraRng: new Rng(16));
        RadioLink link = world.FitRadio(w, new LinkParams { MaxRelays = 8 }, new Rng(17), new Vec2(-1, 0));
        int frames = 0, stills = 0;
        link.Delivered = (p, _) => { if (p is TofPacket) frames++; else if (p is CameraPacket) stills++; };
        link.CorrectionSource = () => new MapCorrection(new Vec3(0.05, 0, 0), 0);
        w.Input.Velocity = new Vec2(0.1, 0);
        world.Run(4);
        _out.WriteLine($"frames {frames}, stills {stills}, corrections {w.CorrectionsApplied}, battery {w.Battery.Soc * 100:F2} %, power {w.Power.Total:F2} W");
        Assert.True(frames > 40);
        Assert.True(stills >= 2);
        Assert.True(w.CorrectionsApplied >= 1);
        Assert.Equal(8, link.RelaysLeft);
        Assert.True(w.Power.Legs > 0 && w.Battery.Soc < 1);
        Assert.True(world.FireStrobe(w));
        Assert.False(world.FireStrobe(w)); // recharging
        Assert.Equal(1, w.StrobeFlashes);
    }

    [Fact]
    public void Its_frames_carry_the_encoder_feet_and_standing_ones_land_where_the_true_feet_are()
    {
        var world = new World(Flat());
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(31), new Vec2(0, 0), 0, tofRng: new Rng(32), cameraRng: new Rng(33));
        RadioLink link = world.FitRadio(w, new LinkParams { MaxRelays = 8 }, new Rng(34), new Vec2(-1, 0));
        int frames = 0, checkedFeet = 0, swinging = 0;
        double worst = 0;
        link.Delivered = (p, _) =>
        {
            if (p is not TofPacket t) return;
            frames++;
            Assert.NotNull(t.Feet);
            Assert.Equal(4, t.Feet!.Length);
            Mat3 r = Mat3.FromQuat(t.EstimatedAttitude);
            for (int i = 0; i < 4; i++)
            {
                if ((t.FeetStance & (1 << i)) == 0) { swinging++; continue; }
                if (w.Body.Legs[i].Phase != Saltopto.Sim.Robots.Walkers.LegPhase.Stance) continue; // lifted since
                worst = System.Math.Max(worst, (t.EstimatedPosition + r * t.Feet[i] - w.Body.Legs[i].Foot).Length);
                checkedFeet++;
            }
        };
        w.Input.Velocity = new Vec2(0.15, 0);
        world.Run(4);
        _out.WriteLine($"frames {frames}, standing feet checked {checkedFeet}, swinging {swinging}, worst {worst * 100:F1} cm");
        Assert.True(checkedFeet > 100);
        Assert.True(swinging > 0); // it walks: some legs are in the air
        Assert.True(worst < 0.05, $"a standing foot drawn {worst * 100:F1} cm off");
    }

    [Fact]
    public void The_base_station_maps_a_box_in_front_of_it_from_its_packets()
    {
        var terrain = new Terrain(12, 0.05);
        terrain.AddBox(new Vec3(1.2, 0, 0.35), new Vec3(0.5, 0.35, 0.7), Materials.PaintedSteel, "cabinet", 0.3);
        terrain.BuildGrid();
        var world = new World(terrain);
        WalkerRobot w = world.AddWalker(new WalkerParams(), new Rng(21), new Vec2(-0.5, 0), 0, tofRng: new Rng(22), cameraRng: new Rng(23));
        RadioLink link = world.FitRadio(w, new LinkParams { MaxRelays = 8 }, new Rng(24), new Vec2(-1, 0));
        var station = new BaseStation(new BaseStationParams(), new MapBounds(terrain.Origin, terrain.Size));
        link.Delivered = station.Receive;
        link.CorrectionSource = () => station.Correction;
        world.Run(1);
        w.Input.Velocity = new Vec2(0.1, 0);
        world.Run(6);
        int cells = station.Map.CountIn(new Vec3(0.85, -0.35, 0.06), new Vec3(1.55, 0.35, 0.8));
        double off = station.LastFrame is PlacedFrame f ? (f.Position - w.Position).Length : 9;
        _out.WriteLine($"cabinet cells {cells} of {station.Map.Count}; base's pose off by {off * 100:F1} cm; walked to x = {w.Position.X:F2}");
        Assert.True(cells >= 20, $"only {cells} cells on the box");
        Assert.True(cells < station.Map.Count);
        Assert.True(off < 0.1);
    }

    [Fact]
    public void Trotting_is_louder_than_crawling()
    {
        int Noises(WalkerGait g)
        {
            var w = new WalkerRobot(new WalkerParams(), Flat(), new Rng(18), new Vec2(-3, 0), 0);
            double t = Run(w, 1);
            w.Input.Gait = g;
            w.Input.Velocity = new Vec2(g == WalkerGait.Trot ? 0.3 : 0.12, 0);
            Run(w, 10, t);
            return w.Noises;
        }
        int crawl = Noises(WalkerGait.Crawl), trot = Noises(WalkerGait.Trot);
        _out.WriteLine($"noises in 10 s: crawl {crawl}, trot {trot}");
        Assert.True(trot > 3 * crawl, $"crawl {crawl}, trot {trot}");
        Assert.True(crawl > 0);
    }
}
