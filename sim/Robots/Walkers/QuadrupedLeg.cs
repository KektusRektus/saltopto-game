using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>Stance: the foot is down and carries. Swing: it steps along an arc. Free: off the ground (lost its
/// footing, or the robot fell); the leg drives its foot to where it is told and pushes on whatever it meets.</summary>
public enum LegPhase { Stance, Swing, Free }

/// <summary>One leg: where its foot is and what it pushes with.</summary>
public sealed class QuadrupedLeg
{
    /// <summary>Hip in the body frame.</summary>
    public Vec3 Hip { get; init; }
    /// <summary>+1 left, -1 right.</summary>
    public int Side => Hip.Y >= 0 ? 1 : -1;
    public bool Front => Hip.X > 0;
    public LegPhase Phase { get; internal set; } = LegPhase.Stance;
    /// <summary>Foot in the world.</summary>
    public Vec3 Foot { get; internal set; }
    /// <summary>What the ground (or whatever the foot presses on) pushes the foot with [N]; the body gets the same
    /// push at the foot point.</summary>
    public Vec3 Force { get; internal set; }
    /// <summary>The foot slid this tick (friction cone exceeded).</summary>
    public bool Slipping { get; internal set; }
    /// <summary>The foot left the leg's reach or joint limits this tick and was let go.</summary>
    public bool OutOfReach { get; internal set; }
    /// <summary>The foot presses on something (a standing foot, or a free one that met something).</summary>
    public bool Touching { get; internal set; }
    /// <summary>How much of its share of the weight the leg takes, 0..1: it unloads before lifting and loads up
    /// after touching down, so the weight moves over smoothly.</summary>
    public double Load { get; internal set; } = 1;
    /// <summary>The foot stands on a loose object (a crate, a stone).</summary>
    public bool OnProp => On >= 0;
    internal bool Unloading;
    internal Vec3 SwingFrom, SwingTo;
    internal double SwingStart;
    /// <summary>The loose object the foot stands on (-1: the ground) and the foot's point on it, in its frame.</summary>
    internal int On = -1;
    internal Vec3 OnLocal;
    /// <summary>Normal of the surface the foot was put on, when it is not the ground's (a wall face); else null.</summary>
    internal Vec3? Face;
    /// <summary>The face a stepping foot is to be put against (becomes <see cref="Face"/> when it lifts).</summary>
    internal Vec3? SwingFace;
    /// <summary>Free leg: where its foot is driven to, from the hip in the body frame (wanted, and where it is now).</summary>
    internal Vec3 CommandWant, Command;
    /// <summary>A step that puts a lost (free) foot back down, outside the gait's own stepping order.</summary>
    internal bool Replacing;
    /// <summary>Free leg: how hard it may push on what it meets, 0..1 (getting up, it pushes only where that helps).</summary>
    internal double PushGain = 1;
}

/// <summary>
/// Joint geometry of a leg: abduction (the leg plane swung out about the body's x axis), hip swing (fore and aft in
/// that plane) and the knee (two equal segments, so the knee only sets the hip-to-foot distance). Knees point
/// backward on the front legs and forward on the hind legs.
/// </summary>
public static class LegKinematics
{
    /// <summary>Joint angles that put the foot at <paramref name="r"/> (from the hip, body frame).</summary>
    public static (double Abduction, double Swing, double Reach) Angles(Vec3 r, int side)
    {
        double a = Math.Atan2(side * r.Y, -r.Z);
        double h = Math.Sqrt(r.Y * r.Y + r.Z * r.Z);
        return (a, Math.Atan2(r.X, h), r.Length);
    }

    /// <summary>Joint angles that put the foot at <paramref name="r"/>, picking of the two equivalent solutions
    /// ((a, s) and (a ± π, ±π - s): the leg plane turned over and the leg swung past straight out) the one inside the
    /// joint limits, or the one nearest to them.</summary>
    public static (double Abduction, double Swing, double Reach) Joints(QuadrupedParams p, Vec3 r, int side)
    {
        var (a, s, d) = Angles(r, side);
        double a2 = a > 0 ? a - Math.PI : a + Math.PI, s2 = (s >= 0 ? Math.PI : -Math.PI) - s;
        return Violation(p, a2, s2) < Violation(p, a, s) - 1e-9 ? (a2, s2, d) : (a, s, d);
    }

    private static double Violation(QuadrupedParams p, double a, double s) =>
        Math.Max(0, Math.Max(p.AbductionMin - a, a - p.AbductionMax)) + Math.Max(0, Math.Abs(s) - p.HipSwingMax);

    public static Vec3 FromAngles(double abduction, double swing, double reach, int side) =>
        new(reach * Math.Sin(swing), side * reach * Math.Cos(swing) * Math.Sin(abduction), -reach * Math.Cos(swing) * Math.Cos(abduction));

    /// <summary>The joints can put the foot at <paramref name="r"/> (with a relative <paramref name="margin"/>).</summary>
    public static bool InLimits(QuadrupedParams p, Vec3 r, int side, double margin = 0)
    {
        var (a, s, d) = Joints(p, r, side);
        double m = margin * Math.PI / 2;
        return a >= p.AbductionMin - m && a <= p.AbductionMax + m && Math.Abs(s) <= p.HipSwingMax + m
               && d >= p.MinReach * (1 - margin) && d <= p.MaxReach * (1 + margin);
    }

    /// <summary>The nearest foot position the joints allow.</summary>
    public static Vec3 Clamp(QuadrupedParams p, Vec3 r, int side)
    {
        if (r.Length < 1e-9) return FromAngles(0, 0, p.MinReach, side);
        var (a, s, d) = Joints(p, r, side);
        return FromAngles(MathUtil.Clamp(a, p.AbductionMin, p.AbductionMax), MathUtil.Clamp(s, -p.HipSwingMax, p.HipSwingMax),
            MathUtil.Clamp(d, p.MinReach, p.MaxReach), side);
    }

    /// <summary>The knee for a foot at <paramref name="r"/> (both from the hip, body frame).</summary>
    public static Vec3 Knee(QuadrupedParams p, Vec3 r, int side, bool front)
    {
        r = Clamp(p, r, side);
        var (a, s, d) = Joints(p, r, side);
        var down = new Vec3(0, side * Math.Sin(a), -Math.Cos(a));
        Vec3 perp = Vec3.UnitX * Math.Cos(s) - down * Math.Sin(s); // in the leg plane, square to hip-foot
        double half = d / 2;
        return r * 0.5 + perp * ((front ? -1 : 1) * Math.Sqrt(Math.Max(0, p.Segment * p.Segment - half * half)));
    }
}
