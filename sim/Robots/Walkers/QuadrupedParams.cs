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
    /// <summary>Hip of the front-left leg in the body frame [m]; the others are mirrored (FL, FR, HL, HR).</summary>
    public Vec3 Hip { get; init; } = new(0.12, 0.08, -0.03);
    /// <summary>Length of each of the two leg segments [m].</summary>
    public double Segment { get; init; } = 0.13;
    public double MaxReach => 2 * Segment * 0.97;
    public double MinReach => 0.06;
    /// <summary>Standing height of the hips above the feet [m].</summary>
    public double StandHeight { get; init; } = 0.18;

    /// <summary>Leg spring and damper, vertical and horizontal [N/m, N·s/m].</summary>
    public double StiffZ { get; init; } = 600;
    public double DampZ { get; init; } = 22;
    public double StiffXY { get; init; } = 150;
    public double DampXY { get; init; } = 12;
    /// <summary>Most force one leg can push with [N].</summary>
    public double Strength { get; init; } = 25;
    /// <summary>Foot friction coefficient.</summary>
    public double Friction { get; init; } = 0.7;

    /// <summary>Crawl gait: before each step the body leans over the other three feet (shift), then the leg swings.</summary>
    public double ShiftTime { get; init; } = 0.4;
    public double SwingTime { get; init; } = 0.35;
    /// <summary>Farthest a foot lands in front of its hip (half a step) [m].</summary>
    public double StepAhead { get; init; } = 0.07;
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
    public double MaxTurn { get; init; } = 0.25;
}
