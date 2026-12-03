using System;
using System.Collections.Generic;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Radio;

/// <summary>The radio fitted to a hopper in a world, and the base station's correction coming back down.</summary>
public class RadioPropertyTests
{
    private static (World, Hopper, RadioLink, List<(Packet P, double T)>) Make()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(4242), level.Spawn, tofRng: new Rng(5150));
        RadioLink link = world.FitRadio(h, new LinkParams(), new Rng(777), level.Base);
        var got = new List<(Packet, double)>();
        link.Delivered = (p, t) => got.Add((p, t));
        return (world, h, link, got);
    }

    [Fact]
    public void Frames_arrive_in_order_with_the_robots_estimate_and_no_truth()
    {
        var (world, h, link, got) = Make();
        world.Run(3);
        Assert.InRange(got.Count, 40, 45); // 15 Hz, near the base: almost nothing lost
        int last = 0;
        foreach (var (p, t) in got)
        {
            var f = Assert.IsType<TofPacket>(p);
            Assert.True(f.Sequence > last);
            last = f.Sequence;
            Assert.True(t >= f.Time);
            Assert.True(t - f.Time < 0.05, $"latency {t - f.Time}");
            Assert.Equal(1, f.ResetCount);
            Assert.Null(f.AppliedCorrection);
        }
        Assert.True(link.Rssi > -60, $"rssi {link.Rssi} next to the base");
        // TofPacket is the only thing that goes out: it has no truth fields to leak
        Assert.DoesNotContain(typeof(TofPacket).GetProperties(), p => p.Name.StartsWith("True", StringComparison.Ordinal));
    }

    [Fact]
    public void Transmitting_costs_radio_power()
    {
        var (world, h, _, _) = Make();
        world.Run(2);
        Assert.True(h.Energy.Radio > 0, "no radio energy used");
        Assert.True(h.Energy.Radio < 0.6 * 2, "radio on all the time");
    }

    [Fact]
    public void A_correction_from_the_base_is_applied_while_standing_and_moves_the_estimate()
    {
        var (world, h, link, got) = Make();
        world.Run(1);
        var c = new MapCorrection(new Vec3(0.2, -0.1, 0.01), 3 * MathUtil.Deg);
        link.CorrectionSource = () => c;
        Vec3 before = h.Firmware.Estimator.Position;
        double yawBefore = h.Firmware.Estimator.Attitude.Yaw;
        world.Run(1);
        Assert.Equal(c, h.AppliedCorrection);
        Assert.Equal(1, h.CorrectionsApplied);
        Assert.Equal(1, link.CorrectionsSent); // sent once: afterwards the robot has it
        // D(x) = Rz(th) x + t for a first correction
        double cs = Math.Cos(c.Theta), sn = Math.Sin(c.Theta);
        var expected = new Vec3(cs * before.X - sn * before.Y + 0.2, sn * before.X + cs * before.Y - 0.1, before.Z + 0.01);
        Assert.True((h.Firmware.Estimator.Position - expected).Length < 0.01, $"{h.Firmware.Estimator.Position} vs {expected}");
        Assert.True(Math.Abs(yawBefore + c.Theta - h.Firmware.Estimator.Attitude.Yaw) < 0.01,
            $"yaw {h.Firmware.Estimator.Attitude.Yaw} vs {yawBefore} + {c.Theta}");
        // later frames carry the correction they were taken with
        world.Run(0.5);
        Assert.Equal(c, ((TofPacket)got[^1].P).AppliedCorrection);
    }

    [Fact]
    public void A_reset_restarts_the_estimate_and_forgets_the_correction()
    {
        var (world, h, link, _) = Make();
        link.CorrectionSource = () => new MapCorrection(new Vec3(0.1, 0, 0), 0);
        world.Run(1.5);
        Assert.NotNull(h.AppliedCorrection);
        h.Reset(new Vec2(h.Position.X, h.Position.Y), 0);
        Assert.Equal(2, h.ResetCount);
        Assert.Null(h.AppliedCorrection);
    }

    [Fact]
    public void Walls_cost_signal()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var link = new RadioLink(new LinkParams(), level.Terrain, new Rng(1), level.Base);
        var b = new Vec3(level.Base.X, level.Base.Y, level.Terrain.Height(level.Base.X, level.Base.Y) + 1);
        // into the ground vs the same distance in the open air above (under the 2.4 m ceiling)
        HopLoss through = link.Hop(b, b + new Vec3(0, 0, -1.2), false), air = link.Hop(b, b + new Vec3(0, 0, 1.2), false);
        Assert.True(through.Obstruction > 20, $"obstruction {through.Obstruction}");
        Assert.Equal(0, air.Obstruction);
        Assert.True(through.Rssi < air.Rssi - 20);
        Assert.True(link.Hop(b, b + new Vec3(0, 0, 1.2), true).Rssi < air.Rssi); // an antenna near the ground loses a bit
    }
}
