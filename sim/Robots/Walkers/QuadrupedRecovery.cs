using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>Firmware: falling over and getting back up.</summary>
public sealed partial class Quadruped
{
    private double _rightT, _rightOkT;
    private int _rightSide = -1, _backSide = 1;
    private double _backT;
    private bool _kick, _standing;

    /// <summary>Gives up on standing: every leg lets its foot go and the walker tries to get up instead.</summary>
    private void Fall()
    {
        Fallen = true;
        _fallT = _rightT = _rightOkT = 0;
        _standing = false;
        _gaitLeg = _trotPair = -1;
        _rearing = false;
        Mat3 R = Mat3.FromQuat(Attitude);
        foreach (QuadrupedLeg l in Legs)
        {
            if (l.Phase == LegPhase.Free) continue;
            LetGo(l, R.TransposeMultiply(l.Foot - (Position + R * l.Hip)));
        }
        foreach (QuadrupedLeg l in Legs) l.Replacing = false;
    }

    /// <summary>
    /// Getting up. Lying on a side (or the back) it rolls itself over: the legs of the side it lies on reach under
    /// the body toward its top side and push the ground there, so the push passes the centre of mass on the top
    /// side and rolls the body upright; the other legs tuck in out of the way. Upright, the legs stand it up under
    /// the hips, and once it is steady they take over as standing legs again.
    /// </summary>
    private void Righting()
    {
        QuadrupedParams P = Params;
        Mat3 R = Mat3.FromQuat(Attitude);
        Vec3 up = R * Vec3.UnitZ;
        double leftUp = (R * Vec3.UnitY).Z;
        _rightT += Dt;
        _kick = false;
        // (once nearly upright it keeps standing up unless it tips well over again, so it does not rock between that
        // and rolling)
        _standing = up.Z > (_standing ? 0.5 : 0.85);
        if (_standing)
        {
            int feet = 0, under = 0;
            Vec3 crouch = R.TransposeMultiply(new Vec3(0, 0, -0.7 * P.StandHeight));
            foreach (QuadrupedLeg l in Legs)
            {
                if (!l.Touching) continue;
                feet++;
                Vec3 off = R.TransposeMultiply(l.Foot - (Position + R * l.Hip)) - crouch - new Vec3(0, l.Side * P.Splay, 0);
                if (off.X * off.X + off.Y * off.Y < 0.05 * 0.05) under++;
            }
            // the feet together push about its weight, no more (all four at full strength would throw it in the air),
            // and gently while it still rocks
            double calm = MathUtil.Clamp(1.5 - AngularVelocity.Length / 2, 0.2, 1);
            double share = Math.Min(1, 1.3 * P.BodyMass * G / (Math.Max(feet, 1) * 0.5 * P.Strength));
            foreach (QuadrupedLeg l in Legs)
            {
                l.PushGain = calm * share;
                // straight down in the world under each hip, crouched (the lower side's feet touch first and lift it
                // level; the gait stands it up)
                l.CommandWant = crouch + new Vec3(0, l.Side * P.Splay, 0);
            }
            // once three feet are down under their hips, it is about level and no longer rocks hard, the standing legs take over (they level it; a
            // foot still in the air is put down by the gait)
            _rightOkT = under >= 3 && up.Z > 0.96 && AngularVelocity.Length < 2 ? _rightOkT + Dt : 0;
            if (_rightOkT > 0.1) Recover();
            return;
        }
        _rightOkT = 0;
        // on its back it rests tipped onto one side (on its ridge and that side's edge): the legs of the upper side,
        // swung out over the back, kick the ground and throw it over the lower edge onto that side (a slow push only
        // props it up at the end of its reach), the lower side's legs tuck in; lying on its side, it rolls up as below.
        // If that does not work for a while, it tries the other way round
        if (up.Z < -0.3)
        {
            _backT += Dt;
            if (_backT > 4)
            {
                _backT = 0;
                _backSide = -_backSide;
            }
            int lower = leftUp < -0.05 ? 1 : leftUp > 0.05 ? -1 : _backSide;
            if (_backT > 2) lower = _backSide; // (stuck: force the chosen way)
            // the upper legs kick: folded in, then straight out at full speed and strength
            double cycle = _backT % 1.5;
            _kick = cycle > 0.9;
            foreach (QuadrupedLeg l in Legs)
            {
                l.PushGain = 1;
                l.CommandWant = l.Side == lower ? new Vec3(0, l.Side * 0.04, -0.08)
                    : LegKinematics.FromAngles(P.AbductionMax, 0, _kick ? P.MaxReach : P.MinReach, l.Side);
            }
            return;
        }
        _backT = 0;
        // lying on a side: the legs of that side push
        if (leftUp < -0.25) _rightSide = 1;
        else if (leftUp > 0.25) _rightSide = -1;
        // straight down into the ground and a bit toward the body's top side (past the centre of mass); the push is
        // held in the world frame, so it keeps pushing down as the body rolls. Swinging round to there, a leg first swings fore (front) or aft (hind) along the
        // ground and turns its abduction there, so the foot does not sweep the ground under the body.
        Vec3 down = R.TransposeMultiply(new Vec3(0, 0, -1));
        Vec3 Horizontal(Vec3 b)
        {
            Vec3 w = R * b;
            return R.TransposeMultiply(new Vec3(w.X, w.Y, 0));
        }
        Vec3 toward = Horizontal(Vec3.UnitZ) + Horizontal(new Vec3(0, _rightSide, 0));
        if (toward.Length > 1e-6) toward = toward.Normalized();
        Vec3 dir = (down + toward * 0.8).Normalized();
        // and gently: no harder once the body rolls the right way at a fair pace (it weighs little and turns easily)
        Vec3 tw = R * toward, axis = Vec3.Cross(new Vec3(tw.X, tw.Y, 0), Vec3.UnitZ);
        double rolling = axis.Length > 1e-6 ? Vec3.Dot(R * AngularVelocity, axis.Normalized()) : 0;
        double governor = MathUtil.Clamp(1 - rolling / 1.5, 0, 1);
        foreach (QuadrupedLeg l in Legs)
        {
            if (l.Side != _rightSide)
            {
                l.PushGain = 1;
                l.CommandWant = new Vec3(0, l.Side * 0.04, -0.08);
                continue;
            }
            // it pushes only with its foot on the side the body should roll to (past the centre of mass), else the
            // push would roll it the other way
            l.PushGain = governor * MathUtil.Clamp((Vec3.Dot(l.Foot - Position, new Vec3(tw.X, tw.Y, 0)) - 0.01) / 0.04, 0, 1);
            Vec3 want = LegKinematics.Clamp(P, dir * P.MaxReach, l.Side);
            var (aw, _, _) = LegKinematics.Joints(P, want, l.Side);
            var (a, sw, _) = LegKinematics.Joints(P, l.Command, l.Side);
            double fore = (l.Front ? 1 : -1) * 90 * MathUtil.Deg;
            if (aw - a > 0.3 && aw > 80 * MathUtil.Deg)
                l.CommandWant = LegKinematics.FromAngles(Math.Abs(sw - fore) < 0.15 ? aw : a, fore, P.MinReach, l.Side);
            else l.CommandWant = want;
        }
    }

    /// <summary>Back on its feet: the legs stand where their feet are and the firmware starts from the pose it has.</summary>
    private void Recover()
    {
        Fallen = false;
        Recoveries++;
        foreach (QuadrupedLeg l in Legs)
        {
            l.PushGain = 1;
            if (!l.Touching) continue; // stays free; the gait puts it down
            l.Phase = LegPhase.Stance;
            l.Load = 0;
            l.Unloading = false;
            l.Face = null;
            l.Replacing = false;
            Plant(l);
        }
        _targetXY = new Vec2(Position.X, Position.Y);
        _targetYaw = Attitude.Yaw;
        _gaitLeg = _skipLeg = _trotPair = -1;
        _lean = _leanRate = _vCmd = new Vec2(0, 0);
        _speed = _pitch = 0;
        _bodyPitch = 0;
        _fallT = 0;
    }
}
