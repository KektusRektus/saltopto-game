using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>
/// Operator commands for one hopper, as they arrive on board. Reference: <c>sim.input</c>.
/// Mutable on purpose: the firmware rewrites <see cref="Stick"/> from <see cref="StickWorld"/>, as the reference does.
/// </summary>
public sealed class HopperInput
{
    /// <summary>Hop direction in the body frame (x forward, y left), magnitude 0..1.</summary>
    public Vec2 Stick { get; set; }
    /// <summary>A direction in the world; turned into <see cref="Stick"/> on board with the robot's own heading.</summary>
    public Vec2? StickWorld { get; set; }
    /// <summary>Lean for a full stick [rad].</summary>
    public double Lean { get; set; } = 10 * MathUtil.Deg;
    /// <summary>Lean chosen by an autonomy layer; overrides <see cref="Lean"/> when set.</summary>
    public double? LeanAuto { get; set; }
    /// <summary>Commanded yaw rate [rad/s].</summary>
    public double YawRate { get; set; }
    /// <summary>Manual winch (hold).</summary>
    public bool Winch { get; set; }
    /// <summary>Hop in place.</summary>
    public bool Jump { get; set; }
    /// <summary>Static scan: hop in place while spinning.</summary>
    public bool Scan { get; set; }
    public bool SpinContinuous { get; set; }
    /// <summary>A photo is due: pause the scan spin around the apex.</summary>
    public bool CameraDue { get; set; }
}
