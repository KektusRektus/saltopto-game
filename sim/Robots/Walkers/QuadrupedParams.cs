using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// A small four-legged walker (not in the reference). Body x forward, y left, z up. Each leg is two equal segments
/// (hip to knee, knee to foot); for the physics a leg is one force carrier between hip and foot: a 3D spring-damper
/// with a strength limit, a friction cone at the foot and a reach limit (|hip - foot| between
/// <see cref="MinReach"/> and <see cref="MaxReach"/>). Joint torques are not simulated.
/// </summary>
public sealed record QuadrupedParams
{
    public double BodyMass { get; init; } = 1.5;
    /// <summary>Body box (length, width, height) [m]: inertia and the shell that hits the ground in a fall.</summary>
    public Vec3 BodySize { get; init; } = new(0.30, 0.16, 0.08);
    /// <summary>A ridge along the top of the body (a handle over the sensor bay) this high above the top face [m]: on
    /// its back the walker never lies flat, it rests tipped onto one side, from where it can roll itself over.</summary>
    public double ShellRidge { get; init; } = 0.03;
    /// <summary>Hip of the front-left leg in the body frame [m]; the others are mirrored (FL, FR, HL, HR).</summary>
    public Vec3 Hip { get; init; } = new(0.12, 0.08, -0.03);
    /// <summary>Length of each of the two leg segments [m].</summary>
    public double Segment { get; init; } = 0.13;
    /// <summary>Hip to foot with the knee at its straightest (152°) and most bent (30°) [m].</summary>
    public double MaxReach => 2 * Segment * 0.97;
    public double MinReach => 0.067;
    /// <summary>Joint limits [rad]: abduction (the leg swung out sideways, + outward; far out so it can lever the
    /// body over from its back), hip swing fore and aft (0 = straight down).</summary>
    public double AbductionMin { get; init; } = -20 * System.Math.PI / 180;
    public double AbductionMax { get; init; } = 180 * System.Math.PI / 180;
    public double HipSwingMax { get; init; } = 135 * System.Math.PI / 180;
    /// <summary>A leg not standing (free) drives its foot toward where it is told; pressed into something it pushes
    /// like this spring [N/m] (up to <see cref="Strength"/>). How fast a free foot moves [m/s].</summary>
    public double FreeStiff { get; init; } = 3000;
    public double FreeSpeed { get; init; } = 1.5;
    /// <summary>Steepest the body tilts nose up or down to follow its feet (climbing) [rad], and when rearing up
    /// against an obstacle.</summary>
    public double MaxPitch { get; init; } = 35 * System.Math.PI / 180;
    public double RearPitch { get; init; } = 55 * System.Math.PI / 180;
    /// <summary>Trot: gain of the foot placement on the velocity error (Raibert) [s].</summary>
    public double TrotPlacement { get; init; } = 0.08;
    /// <summary>Standing height of the hips above the feet [m].</summary>
    public double StandHeight { get; init; } = 0.18;

    /// <summary>Trotting, the standing feet's forces come from a convex MPC of the body (planned over a short
    /// horizon, inside each foot's friction pyramid); off (and in the crawl, rearing up or getting up) they are
    /// the hip springs below.</summary>
    public bool UseMpc { get; init; } = true;
    /// <summary>How often the MPC plans again when no foot comes down or lifts meanwhile [s].</summary>
    public double MpcPeriod { get; init; } = 0.025;
    /// <summary>Leg spring and damper, vertical and horizontal [N/m, N·s/m].</summary>
    public double StiffZ { get; init; } = 600;
    public double DampZ { get; init; } = 22;
    public double StiffXY { get; init; } = 150;
    public double DampXY { get; init; } = 12;
    /// <summary>Most force one leg can push with [N].</summary>
    /// <summary>Body attitude PD made with the standing feet [N·m/rad], [N·m·s/rad].</summary>
    public double AttitudeStiff { get; init; } = 60;
    public double AttitudeDamp { get; init; } = 1.4;
    /// <summary>Share of that attitude control used in the crawl (on three feet the hip springs hold the tilt).</summary>
    public double CrawlAttitude { get; init; } = 0.1;
    public double Strength { get; init; } = 25;
    /// <summary>Foot friction coefficient.</summary>
    public double Friction { get; init; } = 0.7;

    /// <summary>Crawl gait: before each step the body leans over the other three feet (shift), then the leg swings.</summary>
    public double ShiftTime { get; init; } = 0.3;
    public double SwingTime { get; init; } = 0.25;
    /// <summary>Farthest a foot lands in front of its hip (half a step) [m].</summary>
    public double StepAhead { get; init; } = 0.08;
    /// <summary>Longest sideways reach of a step from under the hip [m] (the stance is narrow).</summary>
    public double StepAside { get; init; } = 0.035;
    /// <summary>The feet stand this much further out than the hips [m]: a wider support area.</summary>
    public double Splay { get; init; } = 0.03;
    /// <summary>Swing foot clearance over the higher of lift-off and touchdown [m].</summary>
    public double StepHeight { get; init; } = 0.06;
    /// <summary>How far inside the support triangle the body keeps its weight during a step (0 = anywhere in it,
    /// 1 = on its centroid).</summary>
    public double Lean { get; init; } = 0.5;
    /// <summary>Fastest walk [m/s] and turn [rad/s].</summary>
    public double MaxSpeed { get; init; } = 0.12;
    public double MaxTurn { get; init; } = 0.4;
    /// <summary>Fastest turn when trotting [rad/s] (the pairs re-place two feet at a time, so it turns much faster).</summary>
    public double TrotMaxTurn { get; init; } = 1.2;
    /// <summary>Sitting up: nose-up pitch [rad], height of the hind hips [m], how fast it pitches [rad/s].</summary>
    public double SitPitch { get; init; } = 25 * System.Math.PI / 180;
    public double SitHeight { get; init; } = 0.13;
    public double SitRate { get; init; } = 0.6;
    /// <summary>Trot: time a diagonal pair is in the air [s].</summary>
    public double TrotSwing { get; init; } = 0.15;
    /// <summary>Trot: all four down while the weight passes from one pair to the other [s].</summary>
    public double TrotDouble { get; init; } = 0.04;
    /// <summary>Trot: fastest walk [m/s].</summary>
    public double TrotMaxSpeed { get; init; } = 0.4;
}
