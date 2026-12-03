using System;
using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Xunit;

namespace Saltopto.Tests.Robots;

/// <summary>Invariants of the hopper that must hold for any level and seed, independent of the JS reference.</summary>
public class HopperPropertyTests
{
    private static (World World, Hopper Hopper) Make(int levelSeed, int rngSeed)
    {
        BunkerLevel level = BunkerGenerator.Generate(levelSeed);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams(), new Rng(rngSeed), level.Spawn);
        return (world, h);
    }

    private static void AssertFinite(Hopper h, double t)
    {
        Vec3 p = h.Position, v = h.Velocity, w = h.AngularVelocity;
        Quat q = h.Attitude;
        foreach (double x in new[] { p.X, p.Y, p.Z, v.X, v.Y, v.Z, w.X, w.Y, w.Z, q.W, q.X, q.Y, q.Z, h.Leg.Compression, h.Battery.Soc })
            Assert.True(double.IsFinite(x), $"non-finite state at t={t}");
    }

    [Theory]
    [InlineData(1, 11)]
    [InlineData(7, 4242)]
    [InlineData(42, 3)]
    public void State_stays_finite_attitude_stays_unit_and_battery_only_drains(int levelSeed, int rngSeed)
    {
        var (world, h) = Make(levelSeed, rngSeed);
        h.Input.Stick = new Vec2(0.8, 0.2);
        double lastSoc = h.Battery.Soc;
        for (int i = 0; i < 6 * 20000; i++)
        {
            if (i == 3 * 20000) { h.Input.Stick = new Vec2(0, 0); h.Input.Jump = true; }
            world.Step();
            if (i % 200 != 0) continue;
            AssertFinite(h, world.Time);
            Quat q = h.Attitude;
            double norm = Math.Sqrt(q.W * q.W + q.X * q.X + q.Y * q.Y + q.Z * q.Z);
            Assert.True(Math.Abs(norm - 1) < 1e-9, $"|q| = {norm} at t={world.Time}");
            Assert.True(h.Battery.Soc <= lastSoc, $"battery charged itself at t={world.Time}");
            Assert.InRange(h.Leg.Compression, -1e-3, h.Params.Stroke + 1e-3);
            lastSoc = h.Battery.Soc;
        }
        Assert.True(h.Battery.Soc < 1, "battery never drained");
    }

    [Fact]
    public void Without_commands_the_robot_stays_where_it_was_placed()
    {
        var (world, h) = Make(7, 4242);
        world.Run(0.5); // settle onto the floor
        Vec3 start = h.Position;
        world.Run(3);
        // Hops also counts the few-millimetre bounces of the spawn drop (as the reference does), so check that the
        // firmware never fired the leg instead.
        Assert.DoesNotContain(h.Events, e => e.Name == "release");
        Assert.Equal(HopPhase.Locked, h.Phase);
        Vec3 d = h.Position - start;
        Assert.True(Math.Sqrt(d.X * d.X + d.Y * d.Y) < 0.01, $"drifted {d} without commands");
    }

    [Fact]
    public void Forward_stick_hops_the_robot_forward()
    {
        var (world, h) = Make(7, 4242);
        world.Run(1);
        Vec3 start = h.Position;
        double yaw = h.Attitude.Yaw;
        h.Input.Stick = new Vec2(0.6, 0);
        world.Run(4);
        Assert.True(h.Hops >= 2, $"only {h.Hops} hops");
        Vec3 d = h.Position - start;
        double forward = d.X * Math.Cos(yaw) + d.Y * Math.Sin(yaw);
        double sideways = -d.X * Math.Sin(yaw) + d.Y * Math.Cos(yaw);
        Assert.True(forward > 0.2, $"moved only {forward} m forward ({d})");
        Assert.True(Math.Abs(sideways) < forward, $"moved more sideways ({sideways}) than forward ({forward})");
    }
}
