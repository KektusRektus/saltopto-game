using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// Firmware: the gait mixer (<see cref="WalkerGait.Auto"/>). One number, <see cref="GaitMix"/>, says how much the
/// moment calls for the trot (1) rather than the crawl (0): the speed asked for, times how even the ground ahead is,
/// times how steady the body stands. The mix moves smoothly (up slowly, down quickly: caution wins); the trot's
/// speed and turn limits shrink with it, so on worsening ground it slows down first, and below a threshold it
/// changes to the crawl (between steps, with hysteresis so it does not flicker).
/// </summary>
public sealed partial class Quadruped
{
    private double _mix, _mixT = -1, _slipsSeen;
    private bool _slipped;

    /// <summary>0 = crawl, 1 = trot: how much the speed asked for, the ground ahead and the body's steadiness call
    /// for the trot (worked out also when the gait is chosen by hand, for the display).</summary>
    public double GaitMix => _mix;
    /// <summary>How much faster (or more turning) than the crawl can manage is asked for, 0..1.</summary>
    public double MixDemand { get; private set; }
    /// <summary>How even the ground ahead is (1) or broken: steps, edges, a slope, no foothold (0).</summary>
    public double MixGround { get; private set; }
    /// <summary>How steady the body is (1) or tilted, rocking or slipping (0).</summary>
    public double MixSteady { get; private set; }

    /// <summary>Above this mix the mixer trots, below <see cref="MixToCrawl"/> it crawls.</summary>
    private const double MixToTrot = 0.6, MixToCrawl = 0.35;
    /// <summary>How quickly the mix rises toward what is called for, and falls [s].</summary>
    private const double MixRise = 0.6, MixFall = 0.12;
    /// <summary>How often the ground ahead is looked at again [s].</summary>
    private const double MixLookEvery = 0.05;
    /// <summary>How much farther the mixer looks than the trot's own braking distance [m].</summary>
    private const double MixLookExtra = 0.3;

    private void ResetMixer()
    {
        _mix = 0;
        _mixT = -1;
        _slipsSeen = FootSlips;
        _slipped = false;
        MixDemand = 0;
        MixGround = MixSteady = 1;
    }

    /// <summary>Moves the mix toward what the moment calls for; called every tick before the gait is chosen.</summary>
    private void UpdateMixer()
    {
        QuadrupedParams P = Params;
        // the speed asked for: up to what the crawl does comfortably, nothing calls for the trot
        double v = Input.Velocity.Length, w = Math.Abs(Input.TurnRate);
        double dv = MathUtil.Clamp((v - 0.8 * P.MaxSpeed) / (0.5 * P.TrotMaxSpeed - 0.8 * P.MaxSpeed), 0, 1);
        double dw = MathUtil.Clamp((w - 0.8 * P.MaxTurn) / (0.5 * P.TrotMaxTurn - 0.8 * P.MaxTurn), 0, 1);
        MixDemand = Math.Max(dv, dw);
        if (_time - _mixT >= MixLookEvery || _mixT < 0)
        {
            _mixT = _time;
            MixGround = GroundAhead(v);
        }
        // steadiness: tilted or rocking, or a foot just slipped (that counts for a while)
        Vec3 up = Mat3.FromQuat(Attitude) * Vec3.UnitZ;
        double tilt = Math.Acos(MathUtil.Clamp(up.Z, -1, 1)), rock = new Vec2(AngularVelocity.X, AngularVelocity.Y).Length;
        _slipped = FootSlips != _slipsSeen;
        _slipsSeen = FootSlips;
        MixSteady = _slipped || Fallen || Trapped ? 0 : 1 - MathUtil.Clamp(Math.Max((tilt - 0.08) / 0.25, (rock - 0.3) / 1.5), 0, 1);
        double want = MixDemand * MixGround * MixSteady;
        _mix += (want - _mix) * Math.Min(1, Dt / (want > _mix ? MixRise : MixFall));
    }

    /// <summary>The gait the mixer picks now (with hysteresis about the current one).</summary>
    private WalkerGait MixedGait() =>
        Gait == WalkerGait.Trot ? (_mix < MixToCrawl ? WalkerGait.Crawl : WalkerGait.Trot)
            : (_mix > MixToTrot ? WalkerGait.Trot : WalkerGait.Crawl);

    /// <summary>The share (0..1) of the trot's extra speed over the crawl's it may use now: all of it on good ground,
    /// less and less as the mix falls toward the crawl.</summary>
    private double MixedTrotShare => Input.Gait == WalkerGait.Auto
        ? MathUtil.Clamp((_mix - MixToCrawl) / (MixToTrot - MixToCrawl), 0, 1) : 1;

    /// <summary>How even the ground is along the way it is asked to go, as far as the trot needs to stop and a step
    /// more: 1 for level footholds all the way, less for a slope, 0 for an edge, a step higher than a trot step or no
    /// foothold. Where it stands counts too (it may already be on a slope).</summary>
    private double GroundAhead(double v)
    {
        QuadrupedParams P = Params;
        double c = Math.Cos(Attitude.Yaw), s = Math.Sin(Attitude.Yaw);
        Vec2 dir = v > 1e-6
            ? new Vec2(c * Input.Velocity.X - s * Input.Velocity.Y, s * Input.Velocity.X + c * Input.Velocity.Y) * (1 / v)
            : new Vec2(c, s);
        // (as far as the trot needs to slow down to a crawl and stop, plus the body and a step: the front feet are
        // that far ahead of where it is)
        double vt = P.TrotMaxSpeed, look = vt * vt / (2 * Accel) + vt * P.SwingTime + P.StepAhead + MixLookExtra;
        double zRef = 0, worst = 0;
        int n = 0;
        foreach (QuadrupedLeg l in Legs)
            if (l.Phase == LegPhase.Stance) { zRef += l.Foot.Z; n++; }
        zRef = n > 0 ? zRef / n : Position.Z - P.StandHeight;
        var side = new Vec2(-dir.Y, dir.X);
        var from = new Vec3(Position.X, Position.Y, zRef);
        for (double d = 0; d <= look + 1e-9; d += 0.1)
            foreach (double off in new[] { -P.Hip.Y - P.Splay, P.Hip.Y + P.Splay })
            {
                Vec2 at = new Vec2(Position.X, Position.Y) + dir * d + side * off;
                if (Footholds.Choose(at, from) is not Vec3 h) return 0;
                double dz = Math.Abs(h.Z - zRef);
                // a rise or drop more than about half a trot step high counts fully at a whole step
                worst = Math.Max(worst, MathUtil.Clamp((dz - 0.3 * P.StepHeight) / (0.7 * P.StepHeight), 0, 1));
                Vec3 nrm = GroundNormal(h);
                // a slope from 5° counts fully at 15°
                double slope = Math.Acos(MathUtil.Clamp(nrm.Z, -1, 1));
                worst = Math.Max(worst, MathUtil.Clamp((slope - 5 * MathUtil.Deg) / (10 * MathUtil.Deg), 0, 1));
                if (worst >= 1) return 0;
            }
        return 1 - worst;
    }
}
