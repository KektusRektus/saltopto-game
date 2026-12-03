using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>
/// The hopper's leg: prismatic, two extension springs behind a lever, end stop and bottom stop, a one-way ratchet that
/// keeps landing compression, and an N20 gearmotor winch that raises the ratchet floor; at full stroke a cam releases
/// the leg. State of the leg; the forces are applied in <see cref="Hopper.Step"/> in the reference's order.
/// </summary>
public sealed class HopperLeg
{
    private readonly HopperParams _p;

    public HopperLeg(HopperParams p) => _p = p;

    /// <summary>Compression [m]: 0 = fully extended, <see cref="HopperParams.Stroke"/> = fully compressed.</summary>
    public double Compression { get; internal set; }
    /// <summary>Compression rate [m/s] (positive = compressing).</summary>
    public double CompressionRate { get; internal set; }
    /// <summary>Ratchet floor [m]: the leg cannot extend below this compression while the ratchet is engaged.</summary>
    public double RatchetPosition { get; internal set; }
    public bool RatchetEngaged { get; internal set; } = true;
    /// <summary>Force the ratchet holds [N], last step.</summary>
    public double RatchetForce { get; internal set; }
    /// <summary>Spring force on the foot [N], last step.</summary>
    public double SpringForceNow { get; internal set; }
    /// <summary>Winch current [A] and ratchet speed [m/s], last step.</summary>
    public double WinchCurrent { get; internal set; }
    public double WinchRate { get; internal set; }

    public void Reset()
    {
        Compression = CompressionRate = RatchetPosition = 0;
        RatchetEngaged = true;
        WinchCurrent = WinchRate = 0;
        RatchetForce = SpringForceNow = 0;
    }

    /// <summary>Axial spring force at compression <paramref name="c"/> [N]. Reference: <c>springF(c)</c>.</summary>
    public static double SpringForce(HopperParams p, double c) =>
        p.SpringCount * p.Lever * (p.SpringPreload + p.SpringRate * p.Lever * Math.Max(c, 0));

    /// <summary>Energy stored in the springs at compression <paramref name="c"/> [J]. Reference: <c>springE(c)</c>.</summary>
    public static double SpringEnergy(HopperParams p, double c)
    {
        double s = p.Lever * Math.Max(0, c);
        return p.SpringCount * (p.SpringPreload * s + 0.5 * p.SpringRate * s * s);
    }

    public double SpringForce(double c) => SpringForce(_p, c);
    public double SpringEnergy(double c) => SpringEnergy(_p, c);
}
