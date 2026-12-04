using System;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;
using Xunit;
using Xunit.Abstractions;

namespace Saltopto.Tests.Robots;

/// <summary>On-board point-and-click: hop to a point with the learned lean, back off when stuck.</summary>
public class GoToAssistTests
{
    private readonly ITestOutputHelper _out;
    public GoToAssistTests(ITestOutputHelper output) => _out = output;

    private static (World, Hopper, BunkerLevel) Make(int levelSeed, HopperParams? p = null)
    {
        BunkerLevel level = BunkerGenerator.Generate(levelSeed);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(p ?? new HopperParams(), new Rng(4242), level.Spawn);
        world.Run(1);
        return (world, h, level);
    }

    [Fact]
    public void Lean_follows_the_wanted_distance_within_the_limits()
    {
        var (_, h, _) = Make(7);
        GoToAssist a = h.Assist;
        Assert.Equal(h.Params.LeanMin, a.LeanFor(0), 12);
        Assert.Equal(h.Params.LeanMax, a.LeanFor(10), 12);
        Assert.Equal(Math.Asin(0.5 / a.HopK), a.LeanFor(0.5), 12);
        Assert.True(a.LeanFor(0.3) < a.LeanFor(0.6));
    }

    [Theory]
    [InlineData(1.2, 0.0)]
    [InlineData(-0.8, 1.0)]
    public void Hops_to_a_point_in_the_start_room(double dx, double dy)
    {
        var (world, h, level) = Make(7);
        var target = new Vec2(level.Spawn.X + dx, level.Spawn.Y + dy);
        h.Assist.GoTo(target, world.Time);
        double t0 = world.Time;
        while (h.Assist.State == GoToState.Going && world.Time - t0 < 20) world.Run(0.1);
        double miss = new Vec2(h.Position.X - target.X, h.Position.Y - target.Y).Length;
        _out.WriteLine($"{h.Assist.State} after {world.Time - t0:F1} s, {miss:F2} m from the target, hopK {h.Assist.HopK:F2}, backoffs {h.Assist.Backoffs}");
        Assert.Equal(GoToState.Arrived, h.Assist.State);
        Assert.True(miss < 0.6, $"stopped {miss} m from the target"); // arrive radius 0.35 m on the estimate, plus drift
        Assert.Equal(0, h.Input.Stick.X);
        Assert.Null(h.Input.LeanAuto);
        world.Run(2);
        Assert.Equal(GoToState.Arrived, h.Assist.State);
    }

    [Theory]
    [InlineData(1.2, 0.0)]
    [InlineData(-0.8, 1.0)]
    [InlineData(0.0, -1.0)]
    public void Facing_the_target_the_robot_turns_first_then_hops_there_looking_ahead(double dx, double dy)
    {
        var (world, h, level) = Make(7, new HopperParams { AssistFacesTarget = true });
        var target = new Vec2(level.Spawn.X + dx, level.Spawn.Y + dy);
        double want = Math.Atan2(dy, dx);
        h.Assist.GoTo(target, world.Time);
        double t0 = world.Time, maxErrWhileHopping = 0;
        Vec2 start = new(h.Position.X, h.Position.Y);
        while (h.Assist.State == GoToState.Going && world.Time - t0 < 20)
        {
            world.Run(0.02);
            double ey = h.Attitude.Yaw - want;
            ey -= 2 * Math.PI * Math.Round(ey / (2 * Math.PI));
            // once it has moved off the start, it should be looking (roughly) where it hops
            if (new Vec2(h.Position.X - start.X, h.Position.Y - start.Y).Length > 0.25) maxErrWhileHopping = Math.Max(maxErrWhileHopping, Math.Abs(ey));
        }
        double miss = new Vec2(h.Position.X - target.X, h.Position.Y - target.Y).Length;
        _out.WriteLine($"{h.Assist.State} after {world.Time - t0:F1} s, {miss:F2} m from the target, heading error while hopping up to {maxErrWhileHopping * 180 / Math.PI:F1} deg");
        Assert.Equal(GoToState.Arrived, h.Assist.State);
        Assert.True(miss < 0.6, $"stopped {miss} m from the target");
        Assert.True(maxErrWhileHopping < 30 * MathUtil.Deg, $"heading error {maxErrWhileHopping * 180 / Math.PI:F1} deg");
        Assert.Equal(0, h.Input.YawRate);
        Assert.False(h.Fallen);
    }

    /// <summary>Regression: the lean is chosen once per hop on the ground. Recomputing it in flight from the shrinking
    /// distance (14.9 down to 4.6 degrees) made the firmware set up the wrong touchdown and the robot tipped over.</summary>
    [Fact]
    public void Lean_and_direction_are_held_during_flight()
    {
        var (world, h, level) = Make(7);
        h.Assist.GoTo(new Vec2(level.Spawn.X + 1.5, level.Spawn.Y), world.Time);
        int flightSamples = 0;
        double? leanAtLiftoff = null;
        Vec2 stickAtLiftoff = default;
        bool wasFlying = false;
        while (world.Time < 6 && h.Assist.State == GoToState.Going)
        {
            world.Run(0.005);
            bool flying = h.Phase == HopPhase.Flight && h.Hops > 4; // after the spawn bounces
            if (flying && !wasFlying) { leanAtLiftoff = h.Input.LeanAuto; stickAtLiftoff = h.Input.Stick; }
            if (flying && leanAtLiftoff is not null)
            {
                Assert.Equal(leanAtLiftoff, h.Input.LeanAuto);
                Assert.Equal(stickAtLiftoff, h.Input.Stick);
                flightSamples++;
            }
            wasFlying = flying;
        }
        Assert.True(flightSamples > 50, $"only {flightSamples} samples in flight");
    }

    [Fact]
    public void Learns_its_hop_length_from_its_own_hops()
    {
        var (world, h, level) = Make(7);
        h.Assist.GoTo(new Vec2(level.Spawn.X + 1.5, level.Spawn.Y), world.Time);
        world.Run(8);
        _out.WriteLine($"hopK {h.Assist.HopK}");
        Assert.NotEqual(3.7, h.Assist.HopK);
        Assert.InRange(h.Assist.HopK, 2.5, 6);
    }

    [Fact]
    public void Cancel_gives_the_stick_back()
    {
        var (world, h, level) = Make(7);
        h.Assist.GoTo(new Vec2(level.Spawn.X + 1.5, level.Spawn.Y), world.Time);
        world.Run(0.5);
        Assert.NotEqual(0, h.Input.Stick.X + h.Input.Stick.Y);
        h.Assist.Cancel();
        Assert.Equal(GoToState.Idle, h.Assist.State);
        Assert.Equal(new Vec2(0, 0), h.Input.Stick);
        Assert.Null(h.Input.LeanAuto);
    }

    /// <summary>Targets 30 m away, far outside the bunker: the robot runs into walls. Every run has to end (stuck
    /// after its back-offs, or fallen) with the stick released, and the back-off has to be used.</summary>
    [Fact]
    public void Targets_behind_walls_end_stuck_or_fallen_not_hopping_forever()
    {
        int backoffs = 0;
        foreach ((int seed, int dir) in new[] { (42, 7), (7, 1), (7, 3) })
        {
            var (world, h, level) = Make(seed);
            double ang = dir * Math.PI / 4;
            h.Assist.GoTo(new Vec2(level.Spawn.X + 30 * Math.Cos(ang), level.Spawn.Y + 30 * Math.Sin(ang)), world.Time);
            double t0 = world.Time;
            while (h.Assist.State == GoToState.Going && world.Time - t0 < 60) world.Run(0.1);
            _out.WriteLine($"seed {seed} direction {dir}: {h.Assist.State} after {world.Time - t0:F1} s, back-offs {h.Assist.Backoffs}");
            Assert.Contains(h.Assist.State, new[] { GoToState.Stuck, GoToState.Fallen });
            Assert.Equal(new Vec2(0, 0), h.Input.Stick);
            Assert.Null(h.Input.LeanAuto);
            backoffs += h.Assist.Backoffs;
        }
        Assert.True(backoffs > 0, "the back-off was never used");
    }
}
