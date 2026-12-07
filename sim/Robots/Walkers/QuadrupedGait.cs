using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>Firmware: the gaits (crawl, trot), sitting and rearing up, and the body pose they aim for.</summary>
public sealed partial class Quadruped
{
    private Vec2 _targetXY;
    private double _targetYaw;
    private int _gaitLeg = -1;
    private double _gaitT;
    private Vec2 _lean, _leanRate;
    private int _skipLeg = -1;
    private double _speed;
    private double _pitch;        // sitting: nose up about the hind hips [rad]
    private double _bodyPitch;    // following the feet (a step up, a box, a wall) [rad]
    private int _trotPair = -1;
    private double _trotT;
    private bool _rearing;
    private Vec3 _rearHit, _rearDir;
    private readonly Vec3[] _rearSpot = new Vec3[2];
    private Vec3? _rearFace;
    private Vec2 _vCmd;           // the walking speed asked for, eased [m/s]
    private Vec2 _vBody;          // the body's horizontal velocity, smoothed over a step [m/s]

    /// <summary>How far it sits up, 0..1.</summary>
    public double SitAmount => _pitch / Params.SitPitch;
    /// <summary>Rearing up against something (front feet on top of it or against its face).</summary>
    public bool Rearing => _rearing;
    public WalkerGait Gait { get; private set; }

    private void ResetFirmware(Vec2 spawn, double yaw)
    {
        _targetXY = spawn;
        _targetYaw = yaw;
        _gaitLeg = _skipLeg = _trotPair = -1;
        _lean = _leanRate = _vBody = _vCmd = new Vec2(0, 0);
        _speed = _pitch = _bodyPitch = 0;
        _rearing = false;
        _rightT = _rightOkT = 0;
        foreach (QuadrupedLeg l in Legs) l.Replacing = false;
        ResetMixer();
    }

    private bool Walking => Math.Abs(Input.Velocity.X) + Math.Abs(Input.Velocity.Y) > 1e-3 || Math.Abs(Input.TurnRate) > 1e-3;

    private void Walk()
    {
        QuadrupedParams P = Params;
        _vBody += (new Vec2(Velocity.X, Velocity.Y) - _vBody) * (Dt / 0.1);
        UpdateMixer();
        // a lost foot is put back down first, one at a time, and the gait waits for it (after a step it has begun)
        if (ReplaceFreeLegs() && _gaitLeg < 0 && _trotPair < 0) return;
        // the gait changes only between steps; rearing is done in the crawl
        bool between = _gaitLeg < 0 && _trotPair < 0;
        if (between) Gait = Input.RearUp || _rearing ? WalkerGait.Crawl : Input.Gait == WalkerGait.Auto ? MixedGait() : Input.Gait;
        if (Input.RearUp && !_rearing && between && _pitch <= 0) StartRear();
        if (!Input.RearUp) _rearing = false;
        // sitting up: only between steps, and no walking until it is back on its feet (rearing with nothing ahead
        // to put the front feet on is sitting up)
        bool sit = Input.SitUp || (Input.RearUp && !_rearing);
        if ((sit && between) || _pitch > 0)
        {
            double want = sit ? P.SitPitch : 0;
            _pitch = Math.Abs(want - _pitch) < P.SitRate * Dt ? want : _pitch + Math.Sign(want - _pitch) * P.SitRate * Dt;
            _leanRate += (_lean * -(8.0 * 8.0) - _leanRate * (2 * 8.0)) * Dt;
            _lean += _leanRate * Dt;
            _speed = 0;
            _vCmd = new Vec2(0, 0);
            return;
        }
        // (the mixer lets the trot use less of its extra speed and turn as the ground or the footing worsens)
        double share = MixedTrotShare;
        double vMax = Gait == WalkerGait.Trot ? P.MaxSpeed + (P.TrotMaxSpeed - P.MaxSpeed) * share : P.MaxSpeed;
        double vx = MathUtil.Clamp(Input.Velocity.X, -vMax, vMax), vy = MathUtil.Clamp(Input.Velocity.Y, -vMax, vMax) * 0.6;
        double wMax = Gait == WalkerGait.Trot ? P.MaxTurn + (P.TrotMaxTurn - P.MaxTurn) * share : P.MaxTurn;
        double wz = MathUtil.Clamp(Input.TurnRate, -wMax, wMax);
        bool walking = Walking;
        if (_rearing)
        {
            // walk up to what it rears against, then stand while the front feet go up
            double gap = Vec3.Dot(_rearHit - Nose, _rearDir);
            vx = gap > RearGap ? P.MaxSpeed : 0;
            vy = wz = 0;
            walking = gap > RearGap;
        }
        // trotting, it looks ahead as far as it needs to stop: a drop or a rise more than a step high there (or no
        // foothold at all) and it brakes now, rather than run over the edge with no foot to stop on
        if (Gait == WalkerGait.Trot && !_rearing && (vx != 0 || vy != 0) && EdgeAhead(new Vec2(vx, vy))) vx = vy = 0;
        // speed changes are eased in (the feet are placed for the speed the body is about to have)
        Vec2 dv = new Vec2(vx, vy) - _vCmd;
        double acc = Accel * Dt;
        if (dv.Length > acc) dv *= acc / dv.Length;
        _vCmd += dv;
        vx = _vCmd.X;
        vy = _vCmd.Y;
        // the target pose walks on but never runs more than 5 cm ahead of the body; stalled (no foothold ahead) it
        // still leans on as far as the feet allow, so it can shove something in its way until a foothold frees up
        if (_gaitLeg >= 0 || _trotPair >= 0 || walking)
        {
            // slow down smoothly as the standing feet near the end of their leash (instead of a hard stop there)
            double slack = MathUtil.Clamp((1 - Drift()) / 0.35, 0, 1);
            _speed += (slack - _speed) * Math.Min(1, Dt / 0.15);
            double c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
            _targetXY += new Vec2(c * vx - s * vy, s * vx + c * vy) * (Dt * _speed);
            _targetYaw += wz * Dt * _speed;
        }
        Vec2 ahead = _targetXY - new Vec2(Position.X, Position.Y);
        if (ahead.Length > 0.05) _targetXY = new Vec2(Position.X, Position.Y) + ahead * (0.05 / ahead.Length);
        double yaw = Attitude.Yaw, dyaw = Math.Atan2(Math.Sin(_targetYaw - yaw), Math.Cos(_targetYaw - yaw));
        if (Math.Abs(dyaw) > 0.1) _targetYaw = yaw + Math.Sign(dyaw) * 0.1;
        if (Gait == WalkerGait.Trot)
        {
            Trot(vx, vy, wz);
            return;
        }
        Crawl(vx, vy, wz, walking);
    }

    /// <summary>Whether the ground in the direction of <paramref name="vWant"/> (body frame), within the distance the
    /// trot needs to stop plus a step, has no foothold a trotting foot can take.</summary>
    private bool EdgeAhead(Vec2 vWant)
    {
        QuadrupedParams P = Params;
        double c = Math.Cos(Attitude.Yaw), s = Math.Sin(Attitude.Yaw);
        Vec2 dir = new Vec2(c * vWant.X - s * vWant.Y, s * vWant.X + c * vWant.Y);
        dir *= 1 / dir.Length;
        double v = _vCmd.Length, look = v * v / (2 * Accel) + v * Params.SwingTime + P.StepAhead;
        foreach (QuadrupedLeg l in Legs)
        {
            // the feet leading that way
            Vec2 foot = new(l.Foot.X - Position.X, l.Foot.Y - Position.Y);
            if (foot.X * dir.X + foot.Y * dir.Y < 0) continue;
            Vec2 at = new Vec2(l.Foot.X, l.Foot.Y) + dir * look;
            if (Footholds.Choose(at, l.Foot) is not Vec3 h || Math.Abs(h.Z - l.Foot.Z) > P.StepHeight) return true;
        }
        return false;
    }

    // ---------------------------------------------------------------- crawl

    private void Crawl(double vx, double vy, double wz, bool walking)
    {
        QuadrupedParams P = Params;
        bool rearUp = _rearing && Vec3.Dot(_rearHit - Nose, _rearDir) <= RearGap;
        if (_gaitLeg < 0)
        {
            // pick the leg farthest from where it should stand (a free gait: walking, turning or settling after)
            // but among the feet that need it, prefer one whose lifting needs little sideways lean from where the
            // body leans now (that gives the classic crawl order: two legs of one side, then two of the other)
            int pick = -1;
            double best = double.MinValue, minErr = walking ? 0.01 : SettleError;
            Vec2 now = _targetXY + _lean;
            for (int i = 0; i < 4; i++)
            {
                QuadrupedLeg l = Legs[i];
                if (l.Phase != LegPhase.Stance) continue;
                double e = rearUp && i < 2 ? (_rearSpot[i] - l.Foot).Length
                    : (Landing(i, vx, vy, wz) - new Vec2(l.Foot.X, l.Foot.Y)).Length + (l.Face is null ? 0 : 1);
                // a leg stretched near the end of its reach (left behind on a slope or below a step) goes first
                Vec3 hipNow = Position + Mat3.FromQuat(Attitude) * l.Hip;
                e += 2 * Math.Max(0, (l.Foot - hipNow).Length / P.MaxReach - 0.9);
                if (e <= minErr || i == _skipLeg) continue;
                if (!ThreeDown(i, out Vec2[] t3)) continue;
                double shift = (InTriangle(now, t3, 1 - P.Lean) - now).Length;
                double score = e - LeanCost * shift;
                if (score > best) { best = score; pick = i; }
            }
            if (pick < 0)
            {
                double w0 = 4;
                _leanRate += (_lean * -(w0 * w0) - _leanRate * (2 * w0)) * Dt;
                _lean += _leanRate * Dt;
                return;
            }
            _gaitLeg = pick;
            _skipLeg = -1;
            _gaitT = 0;
        }
        int leg = _gaitLeg;
        QuadrupedLeg L = Legs[leg];
        if (L.Phase == LegPhase.Free || !ThreeDown(leg, out Vec2[] tri))
        {
            // lost the leg (or another one) meanwhile: start over (a foot already in the air still comes down)
            if (L.Phase == LegPhase.Swing)
            {
                SwingArc(L, P.SwingTime);
                if (L.Phase == LegPhase.Swing) return;
            }
            _gaitLeg = -1;
            return;
        }
        double tShift = P.ShiftTime, tSwing = P.SwingTime;
        _gaitT += Dt;
        // lean: move the body target into the triangle of the three feet that stay down (shrunk toward its
        // centroid, so the weight is well inside), easing in over the shift
        Vec2 wantLean = InTriangle(_targetXY, tri, 1 - P.Lean) - _targetXY;
        // gently: a quick lean is a horizontal push at hip height, which tips the body over the support edge
        // (critically damped, so the lean starts and stops without a jolt)
        double wn = 3.0 / (P.ShiftTime * 0.5 + 0.1);
        _leanRate += ((wantLean - _lean) * (wn * wn) - _leanRate * (2 * wn)) * Dt;
        _lean += _leanRate * Dt;
        KeepFeetInReach();
        if (L.Phase == LegPhase.Swing || L.Unloading)
        {
            // on three feet the body may walk on only inside their triangle
            Vec2 at = _targetXY + _lean, inside = InTriangle(at, tri, 1 - 0.5 * P.Lean);
            _targetXY += inside - at;
        }

        // lift only once the weight is over the three other feet (or after waiting long enough)
        var body = new Vec2(Position.X, Position.Y);
        bool over = (InTriangle(body, tri, 1 - 0.5 * P.Lean) - body).Length < 0.004;
        // a leg the lean has stretched to the end of its reach must go now (inside the triangle, if not well inside)
        Vec3 hipL = Position + Mat3.FromQuat(Attitude) * L.Hip;
        if (!over && (L.Foot - hipL).Length > ReachLimit * P.MaxReach && (InTriangle(body, tri, 1) - body).Length < 0.004) over = true;
        if (L.Phase == LegPhase.Stance && !L.Unloading && !over && _gaitT >= 4 * tShift)
        {
            // the weight never got over the other three: lifting now would tip it, so try another leg
            _skipLeg = leg;
            _gaitLeg = -1;
            return;
        }
        if (L.Phase == LegPhase.Stance && !L.Unloading && _gaitT >= tShift && over)
        {
            Vec3? spot;
            Vec3? face = null;
            if (rearUp && leg < 2)
            {
                spot = _rearSpot[leg];
                face = _rearFace;
                if (!Reachable(leg, spot.Value, face)) spot = null;
            }
            else spot = FindFoothold(leg, Landing(leg, vx, vy, wz), StepReach);
            // a step to (nearly) where the foot already is gains nothing: stepping in place forever at an edge is
            // being stuck too
            if (spot is Vec3 sp && !rearUp && L.Face is null
                && new Vec2(sp.X - L.Foot.X, sp.Y - L.Foot.Y).Length < 0.015 && Math.Abs(sp.Z - L.Foot.Z) < 0.01) spot = null;
            if (spot is null)
            {
                Stalled = true; // nowhere to step: stand and wait for another command
                _gaitLeg = -1;
                _skipLeg = leg;
                return;
            }
            Stalled = false;
            L.SwingTo = spot.Value;
            L.SwingFace = face;
            L.Unloading = true; // hand its weight to the other three first
        }
        if (L.Phase == LegPhase.Stance && L.Unloading && L.Load <= 0.02) Lift(L);
        if (L.Phase == LegPhase.Swing)
        {
            SwingArc(L, tSwing);
            if (L.Phase == LegPhase.Stance) _gaitLeg = -1;
        }
    }

    /// <summary>The other three feet are down (stance); their positions.</summary>
    private bool ThreeDown(int leg, out Vec2[] tri)
    {
        tri = new Vec2[3];
        for (int i = 0, m = 0; i < 4; i++)
        {
            if (i == leg) continue;
            if (Legs[i].Phase != LegPhase.Stance) return false;
            tri[m++] = new Vec2(Legs[i].Foot.X, Legs[i].Foot.Y);
        }
        return true;
    }

    /// <summary>Puts lost feet back on the ground: a free leg (not fallen) steps to where it should stand, at once
    /// and outside the gait's order (it carries nothing, so there is nothing to hand over first).</summary>
    /// <returns>Whether a leg is still being put back.</returns>
    private bool ReplaceFreeLegs()
    {
        bool busy = false;
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            if (l.Phase == LegPhase.Swing && l.Replacing)
            {
                SwingArc(l, Params.SwingTime);
                if (l.Phase == LegPhase.Stance) l.Replacing = false;
                else busy = true;
            }
        }
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            if (l.Phase != LegPhase.Free) continue;
            if (_gaitLeg == i) _gaitLeg = -1;
            // meanwhile it holds the foot under the hip
            l.CommandWant = LegKinematics.FromAngles(0, 0, Params.StandHeight, l.Side) + new Vec3(0, l.Side * Params.Splay, 0);
            if (busy) continue;
            busy = true;
            Vec3? spot = FindFoothold(i, Landing(i, 0, 0, 0), StepReach);
            if (spot is null) continue;
            l.SwingTo = spot.Value;
            l.SwingFace = null;
            l.Replacing = true;
            Lift(l);
        }
        return busy;
    }

    /// <summary>Whether leg <paramref name="li"/>, handing its load off, may lift a little early: it is the crawl's
    /// stepping leg and no other leg is off the ground.</summary>
    private bool EarlyLiftOk(int li)
    {
        if (Gait != WalkerGait.Crawl || li != _gaitLeg) return false;
        for (int i = 0; i < 4; i++)
            if (i != li && Legs[i].Phase != LegPhase.Stance) return false;
        return true;
    }

    private void Lift(QuadrupedLeg L)
    {
        L.Unloading = false;
        L.SwingFrom = L.Foot;
        L.SwingStart = _time;
        L.Face = L.SwingFace;
        L.On = -1;
        L.Phase = LegPhase.Swing;
    }

    /// <summary>Holds the body target back where a foot that stays down would end up too far from where it should
    /// stand under the body (its hip, splayed out): the gait has to catch up with a step first, so the walk slows to
    /// what the legs can keep up with and the support area keeps its shape.</summary>
    private void KeepFeetInReach()
    {
        QuadrupedParams P = Params;
        double lim = LeashLength;
        double c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        for (int pass = 0; pass < 2; pass++)
            for (int i = 0; i < 4; i++)
            {
                QuadrupedLeg l = Legs[i];
                if (l.Phase != LegPhase.Stance || i == _gaitLeg || l.Face is not null) continue; // the stepping leg goes anyway
                Vec3 h = l.Hip + new Vec3(0, l.Side * P.Splay, 0);
                Vec2 home = _targetXY + new Vec2(c * h.X - s * h.Y, s * h.X + c * h.Y);
                Vec2 d = home - new Vec2(l.Foot.X, l.Foot.Y);
                double len = d.Length;
                if (len > lim) _targetXY -= d * ((len - lim) / len);
            }
        if (_rearing) return;
        // and in 3-D: on a slope (the body pitched, its hips higher over the feet behind) a foot within the leash may
        // still be out of the leg's reach; the body waits for that leg to step instead of pulling it off its foothold
        Mat3 rt = Mat3.FromQuat(Quat.FromAxisAngle(Vec3.UnitZ, _targetYaw) * Quat.FromAxisAngle(Vec3.UnitY, -(_bodyPitch + _pitch)));
        double reach = ReachLimit * P.MaxReach;
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            if (l.Phase != LegPhase.Stance || i == _gaitLeg || l.Face is not null) continue;
            Vec3 hip = new Vec3(_targetXY.X + _lean.X, _targetXY.Y + _lean.Y, Position.Z) + rt * l.Hip;
            Vec3 d = l.Foot - hip;
            double dz = Math.Abs(d.Z), h = new Vec2(d.X, d.Y).Length;
            if (dz >= reach || h < 1e-9) continue;
            double hMax = Math.Sqrt(reach * reach - dz * dz);
            if (h > hMax) _targetXY += new Vec2(d.X, d.Y) * ((h - hMax) / h);
        }
    }

    /// <summary>How far (of its reach) a standing leg may be stretched before the body waits for it to step.</summary>
    private const double ReachLimit = 0.95;

    /// <summary>The largest distance of a standing foot (not the stepping one) from its home spot, as a fraction of
    /// the leash.</summary>
    private double Drift()
    {
        QuadrupedParams P = Params;
        double lim = LeashLength, worst = 0;
        double c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            if (l.Phase != LegPhase.Stance || i == _gaitLeg || l.Face is not null) continue;
            Vec3 h = l.Hip + new Vec3(0, l.Side * P.Splay, 0);
            Vec2 home = _targetXY + new Vec2(c * h.X - s * h.Y, s * h.X + c * h.Y);
            worst = Math.Max(worst, (home - new Vec2(l.Foot.X, l.Foot.Y)).Length / lim);
        }
        return worst;
    }

    /// <summary>How far a foot that stays down may get from its home spot, in step lengths.</summary>
    private const double Leash = 1.4;

    /// <summary>How far a foot that stays down may get from its home spot [m]: in the trot as far as a step reaches
    /// (its feet land well ahead and the Raibert correction moves them more).</summary>
    private double LeashLength => Gait == WalkerGait.Trot ? StepReach : Leash * Math.Max(Params.StepAhead, Params.StepAside);

    // ---------------------------------------------------------------- trot

    private static readonly int[][] Pairs = { new[] { 0, 3 }, new[] { 1, 2 } };

    /// <summary>Trot: a diagonal pair swings while the other stands, then they swap; in a short double support the
    /// landed pair takes the weight over while the next one hands it off. Feet land where the hip will be at
    /// mid-stance, plus a correction for how much faster or slower than asked the body moves (Raibert: a body
    /// running ahead is caught by a longer step), so it balances itself dynamically.</summary>
    private void Trot(double vx, double vy, double wz)
    {
        QuadrupedParams P = Params;
        double ts = P.TrotSwing, td = P.TrotDouble;
        double lead = ts + (ts + td) / 2;
        // no lean in a trot
        _leanRate += (_lean * -(16.0 * 16.0) - _leanRate * (2 * 16.0)) * Dt;
        _lean += _leanRate * Dt;
        KeepFeetInReach();
        if (_trotPair < 0)
        {
            foreach (QuadrupedLeg l in Legs) if (l.Phase != LegPhase.Stance) return; // a lost foot goes down first
            double e0 = PairError(0, vx, vy, wz, lead), e1 = PairError(1, vx, vy, wz, lead);
            if (!Walking && Math.Max(e0, e1) < SettleError) return;
            if (!LiftPair(e0 >= e1 ? 0 : 1, vx, vy, wz, lead)) return;
        }
        _trotT += Dt;
        foreach (int i in Pairs[_trotPair])
        {
            QuadrupedLeg L = Legs[i];
            if (L.Phase == LegPhase.Swing && !L.Replacing) SwingArc(L, ts);
        }
        int next = 1 - _trotPair;
        if (_trotT >= ts)
        {
            double e = PairError(next, vx, vy, wz, lead);
            bool go = Walking || e >= SettleError || PairError(_trotPair, vx, vy, wz, lead) >= SettleError;
            if (go) foreach (int i in Pairs[next]) Legs[i].Unloading = true;
            if (_trotT >= ts + td)
            {
                foreach (int i in Pairs[next]) Legs[i].Unloading = false;
                // a foot of the swinging pair that has not landed yet (it was held up) lands now
                foreach (int i in Pairs[_trotPair])
                    if (Legs[i].Phase == LegPhase.Swing && !Legs[i].Replacing) Touchdown(Legs[i], Legs[i].SwingTo);
                _trotPair = -1;
                // (all four down: the mixer may hand over to the crawl here, so the next pair stays down)
                bool toCrawl = Input.Gait == WalkerGait.Auto && MixedGait() == WalkerGait.Crawl;
                if (go && !toCrawl) LiftPair(next, vx, vy, wz, lead);
            }
        }
    }

    private double PairError(int pair, double vx, double vy, double wz, double lead)
    {
        double e = 0;
        foreach (int i in Pairs[pair]) e = Math.Max(e, (Landing(i, vx, vy, wz, lead) - new Vec2(Legs[i].Foot.X, Legs[i].Foot.Y)).Length);
        return e;
    }

    /// <summary>Lifts a diagonal pair toward their footholds; false (and stalled) if one of them has none.</summary>
    private bool LiftPair(int pair, double vx, double vy, double wz, double lead)
    {
        var spots = new Vec3[2];
        for (int k = 0; k < 2; k++)
        {
            int i = Pairs[pair][k];
            if (Legs[i].Phase != LegPhase.Stance) return false;
            if (FindFoothold(i, Landing(i, vx, vy, wz, lead), TrotReach) is not Vec3 spot)
            {
                Stalled = true;
                return false;
            }
            spots[k] = spot;
        }
        Stalled = false;
        for (int k = 0; k < 2; k++)
        {
            QuadrupedLeg L = Legs[Pairs[pair][k]];
            L.SwingTo = spots[k];
            L.SwingFace = null;
            Lift(L);
        }
        _trotPair = pair;
        _trotT = 0;
        return true;
    }

    // ---------------------------------------------------------------- swing and touchdown

    /// <summary>Moves a swinging foot along its path; lands it at the end, or early where it meets the top of
    /// something. A step up or down (or onto a face) goes up first, then across, then down, so the foot clears the
    /// edge; a level step is one smooth arc.</summary>
    private void SwingArc(QuadrupedLeg L, double tSwing)
    {
        double u = MathUtil.Clamp((_time - L.SwingStart) / tSwing, 0, 1);
        Vec3 a = L.SwingFrom, b = L.SwingTo;
        if (L.Face is Vec3 face)
        {
            // onto a face: forward low to its foot, then up along it (a curve through a point just off its base)
            double k = Smooth(u);
            Vec3 c = new Vec3(b.X, b.Y, a.Z + 0.03) + face * 0.04;
            L.Foot = a * ((1 - k) * (1 - k)) + c * (2 * k * (1 - k)) + b * (k * k);
        }
        else if (Math.Abs(b.Z - a.Z) > 0.03)
        {
            // (up a step: high enough over its edge; down one: no higher than it started)
            double peak = Math.Max(a.Z + 0.02, b.Z + Params.StepHeight);
            // (rising it already moves on a little: straight up under the hip the leg would have to fold too far)
            if (u < 0.35)
            {
                double k = Smooth(u / 0.35), m = 0.3 * k;
                L.Foot = new Vec3(a.X + (b.X - a.X) * m, a.Y + (b.Y - a.Y) * m, a.Z + (peak - a.Z) * k);
            }
            else if (u < 0.7)
            {
                double k = 0.3 + 0.7 * Smooth((u - 0.35) / 0.35);
                L.Foot = new Vec3(a.X + (b.X - a.X) * k, a.Y + (b.Y - a.Y) * k, peak);
            }
            else L.Foot = new Vec3(b.X, b.Y, peak + (b.Z - peak) * Smooth((u - 0.7) / 0.3));
        }
        else
        {
            double lift = Params.StepHeight + Math.Max(0, b.Z - a.Z);
            L.Foot = a + (b - a) * Smooth(u) + new Vec3(0, 0, lift * Math.Sin(Math.PI * u));
        }
        if (u > 0.5 && L.Face is null)
        {
            // met the top of something on the way down (a stone that rolled in): stand on it
            Probe(L.Foot, out double depth, out Vec3 n);
            if (depth > 0 && n.Z > 0.5)
            {
                Touchdown(L, L.Foot + n * Math.Min(depth, 0.05));
                return;
            }
        }
        if (u >= 1) Touchdown(L, b);
    }

    private static double Smooth(double u) => u * u * (3 - 2 * u);

    private void Touchdown(QuadrupedLeg L, Vec3 at)
    {
        L.Foot = at;
        L.Phase = LegPhase.Stance;
        L.Load = 0;
        L.Unloading = false;
        Steps++;
        Plant(L);
    }

    /// <summary>Notes what a foot that just came down stands on.</summary>
    private void Plant(QuadrupedLeg l)
    {
        if (l.Face is Vec3 face)
        {
            // against a face: whatever is just behind it
            l.On = _props?.Penetration(l.Foot - face * 0.015, out _, out _) ?? -1;
            if (l.On >= 0) l.OnLocal = _props!.ToLocal(l.On, l.Foot);
            return;
        }
        l.On = _props?.PropAt(l.Foot, 0.012) ?? -1;
        if (l.On < 0) return;
        if (_props!.NormalAt(l.On, l.Foot).Z < 0.5)
        {
            // on the steep side of a stone: it slips straight off to the floor
            l.On = -1;
            l.Foot = new Vec3(l.Foot.X, l.Foot.Y, _props.Ground.TopAt(l.Foot.X, l.Foot.Y));
            FootSlips++;
            return;
        }
        l.OnLocal = _props.ToLocal(l.On, l.Foot);
    }

    /// <summary>A foot on a loose object moves with it; if the object has rolled or slid out from under it (the foot
    /// is on its side, not its top), the foot drops to whatever is below.</summary>
    private void FollowProp(QuadrupedLeg l)
    {
        if (l.On < 0 || _props is null) return;
        Vec3 at = _props.ToWorld(l.On, l.OnLocal);
        if (l.Face is null && _props.NormalAt(l.On, at).Z < 0.5)
        {
            l.On = -1;
            l.Foot = new Vec3(at.X, at.Y, _props.Ground.TopAt(at.X, at.Y));
            l.Slipping = true;
            FootSlips++;
            return;
        }
        l.Foot = at;
    }

    // ---------------------------------------------------------------- where to step

    /// <summary>A foot this far from where it should stand is re-placed even with no command [m].</summary>
    private const double SettleError = 0.03;

    /// <summary>Time for a leg to take up or hand over its weight [s].</summary>
    private const double LoadTime = 0.08;

    /// <summary>The share of its strength a leg is expected to push with <paramref name="ahead"/> seconds from now:
    /// a standing leg ramps its load up or (handing it off) down, a swinging leg pushes from when it lands, a free
    /// one not at all (for the body MPC).</summary>
    private double PlannedLoad(QuadrupedLeg l, double ahead)
    {
        double ramp = Gait == WalkerGait.Trot ? Params.TrotDouble : LoadTime;
        switch (l.Phase)
        {
            case LegPhase.Stance:
                return l.Unloading ? Math.Max(0, l.Load - ahead / ramp) : Math.Min(1, l.Load + ahead / ramp);
            case LegPhase.Swing:
                double dur = l.Replacing || Gait != WalkerGait.Trot ? Params.SwingTime : Params.TrotSwing;
                double land = l.SwingStart + dur - _time;
                return ahead <= land ? 0 : Math.Min(1, (ahead - land) / ramp);
            default:
                return 0;
        }
    }

    /// <summary>How much a needed sideways lean counts against a leg when choosing which one steps [m/m].</summary>
    private const double LeanCost = 1.5;

    /// <summary>Where leg <paramref name="i"/> should land: under its hip at the pose the body will have half a stance
    /// after the touchdown. The crawl keeps steps inside an ellipse (StepAhead along, StepAside across) so the
    /// support area keeps its shape; the trot is limited only by the leg's reach and adds the Raibert correction.</summary>
    private Vec2 Landing(int i, double vx, double vy, double wz, double lead = -1)
    {
        QuadrupedParams P = Params;
        bool trot = lead >= 0;
        if (!trot) lead = P.SwingTime + 1.5 * (P.ShiftTime + P.SwingTime);
        double turn = MathUtil.Clamp(wz * lead, -0.35, 0.35), yawTd = _targetYaw + turn, c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        double gx = vx * lead, gy = vy * lead;
        // a step may put the foot only so far in front of (or behind) its hip: longer steps would bring the hind
        // feet up under the front ones and leave no support area (an ellipse in the body frame: along, across);
        // the trot's steps are short in time, so they may be longer
        double ax = trot ? P.StepAhead * 1.5 : P.StepAhead, ay = trot ? P.StepAside * 1.5 : P.StepAside;
        double el = Math.Sqrt(gx * gx / (ax * ax) + gy * gy / (ay * ay));
        if (el > 1) { gx /= el; gy /= el; }
        Vec2 at = _targetXY + new Vec2(c * gx - s * gy, s * gx + c * gy);
        if (trot)
        {
            // Raibert: a body pushed faster than its target moves is caught by a longer step that way (and a slower
            // one by a shorter step); the target's own pace is set by the leg springs, so only the difference counts
            Vec2 vTarget = new Vec2(c * vx - s * vy, s * vx + c * vy) * _speed;
            Vec2 r = (_vBody - vTarget) * P.TrotPlacement;
            if (r.Length > P.StepAhead) r *= P.StepAhead / r.Length;
            at += r;
        }
        double cy = Math.Cos(yawTd), sy = Math.Sin(yawTd);
        Vec3 h = Legs[i].Hip + new Vec3(0, Legs[i].Side * P.Splay, 0);
        return new Vec2(at.X + cy * h.X - sy * h.Y, at.Y + sy * h.X + cy * h.Y);
    }

    /// <summary>The point of the triangle <paramref name="t"/>, shrunk toward its centroid to <paramref name="scale"/>,
    /// nearest to <paramref name="p"/>.</summary>
    private static Vec2 InTriangle(Vec2 p, Vec2[] t, double scale)
    {
        Vec2 c = (t[0] + t[1] + t[2]) * (1.0 / 3);
        var v = new Vec2[3];
        for (int i = 0; i < 3; i++) v[i] = c + (t[i] - c) * scale;
        // inside: all edge cross products have the same sign
        double s0 = Cross(v[1] - v[0], p - v[0]), s1 = Cross(v[2] - v[1], p - v[1]), s2 = Cross(v[0] - v[2], p - v[2]);
        if ((s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0)) return p;
        Vec2 best = c;
        double bd = double.MaxValue;
        for (int i = 0; i < 3; i++)
        {
            Vec2 a = v[i], b = v[(i + 1) % 3], ab = b - a;
            double u = MathUtil.Clamp(((p.X - a.X) * ab.X + (p.Y - a.Y) * ab.Y) / Math.Max(1e-12, ab.X * ab.X + ab.Y * ab.Y), 0, 1);
            Vec2 q = a + ab * u;
            double d = (q - p).Length;
            if (d < bd) { bd = d; best = q; }
        }
        return best;
    }

    private static double Cross(Vec2 a, Vec2 b) => a.X * b.Y - a.Y * b.X;

    /// <summary>The wanted spot (no farther than <paramref name="reach"/> from the hip, horizontally), or the
    /// nearest acceptable one: a shorter step first (something in the way ahead), then spots around it within 12 cm.</summary>
    private Vec3? FindFoothold(int leg, Vec2 want, double reach)
    {
        QuadrupedLeg L = Legs[leg];
        Vec3 hipNow = Position + Mat3.FromQuat(Attitude) * L.Hip;
        Vec2 fromHip = want - new Vec2(hipNow.X, hipNow.Y);
        if (fromHip.Length > reach) want = new Vec2(hipNow.X, hipNow.Y) + fromHip * (reach / fromHip.Length);
        Vec3 from = L.Foot;
        if (Footholds.Choose(want, from) is Vec3 v && Reachable(leg, v, null)) return v;
        var back = new Vec2(from.X, from.Y);
        if (L.Phase == LegPhase.Free) back = new Vec2(hipNow.X, hipNow.Y);
        for (double f = 0.75; f > 0.2; f -= 0.25)
            if (Footholds.Choose(back + (want - back) * f, from) is Vec3 u && Reachable(leg, u, null)) return u;
        for (double r = 0.04; r <= 0.12 + 1e-9; r += 0.04)
            for (int k = 0; k < 8; k++)
            {
                double a = k * Math.PI / 4;
                if (Footholds.Choose(want + new Vec2(Math.Cos(a) * r, Math.Sin(a) * r), from) is Vec3 w && Reachable(leg, w, null)) return w;
            }
        return null;
    }

    /// <summary>Farthest a new foothold may be from its hip, horizontally [m]: what the leg reaches at standing
    /// height, less a margin for the body to move on.</summary>
    private double StepReach => Math.Sqrt(Math.Max(0, Params.MaxReach * Params.MaxReach - Params.StandHeight * Params.StandHeight)) * 0.8;

    /// <summary>The trot may reach farther (the step is short in time, and the Raibert correction needs room).</summary>
    private double TrotReach => StepReach * 1.15;

    /// <summary>The leg can stand on <paramref name="spot"/>: at the pose the body would take with that foot there
    /// (its height and pitch follow the feet), the joints reach it with some margin. That allows stepping up onto a
    /// box or down a step about half a leg high, and rejects a pit.</summary>
    private bool Reachable(int leg, Vec3 spot, Vec3? face)
    {
        if (double.IsNaN(spot.Z) || spot.Z < -10) return false;
        Pose(leg, spot, face is not null, false, out Vec3 target, out Quat qt);
        Mat3 Rt = Mat3.FromQuat(qt);
        for (int j = 0; j < 4; j++)
        {
            QuadrupedLeg l = Legs[j];
            if (j != leg && l.Phase == LegPhase.Free) continue;
            Vec3 f = j == leg ? spot : l.Phase == LegPhase.Swing ? l.SwingTo : l.Foot;
            Vec3 r = Rt.TransposeMultiply(f - (target + Rt * l.Hip));
            // the stepping leg with a margin; the others must just still reach where they stand
            if (!LegKinematics.InLimits(Params, r, l.Side, j == leg ? -0.04 : 0)) return false;
        }
        return true;
    }

    // ---------------------------------------------------------------- body pose

    /// <summary>How quickly the walking speed may change [m/s²].</summary>
    private const double Accel = 0.6;

    /// <summary>Hip height over a foot put against a face [m] (below it: the leg reaches forward and up).</summary>
    private const double FaceClear = -0.02;
    /// <summary>How close the nose walks up to what it rears against [m].</summary>
    private const double RearGap = 0.09;

    /// <summary>The body pose the firmware aims for.</summary>
    private void BodyTarget(out Vec3 target, out Quat qt)
    {
        if (Fallen || Trapped)
        {
            target = Position;
            qt = Attitude;
            return;
        }
        Pose(-1, default, false, true, out target, out qt);
    }

    /// <summary>The body pose for the feet where they are (or, with <paramref name="leg"/> &gt;= 0, with that foot at
    /// <paramref name="spot"/>): each end of the body (front, hind) stands its legs' height over its feet, the body
    /// pitches to match (a step up, a box, a wall), within limits; sitting up adds its own pitch.</summary>
    private void Pose(int leg, Vec3 spot, bool face, bool filter, out Vec3 target, out Quat qt)
    {
        QuadrupedParams P = Params;
        double hF = EndHeight(0, leg, spot, face), hH = EndHeight(2, leg, spot, face);
        if (double.IsNaN(hF) && double.IsNaN(hH)) hF = hH = Position.Z + P.Hip.Z;
        else if (double.IsNaN(hF)) hF = hH;
        else if (double.IsNaN(hH)) hH = hF;
        double lim = _rearing ? P.RearPitch : P.MaxPitch;
        double want = MathUtil.Clamp(Math.Atan2(hF - hH, 2 * P.Hip.X), -lim, lim), pitch = want;
        if (filter)
        {
            double rate = 0.8 * Dt;
            _bodyPitch = Math.Abs(want - _bodyPitch) < rate ? want : _bodyPitch + Math.Sign(want - _bodyPitch) * rate;
            pitch = _bodyPitch;
        }
        Quat qy = Quat.FromAxisAngle(Vec3.UnitZ, _targetYaw);
        Quat qp = qy * Quat.FromAxisAngle(Vec3.UnitY, -pitch);
        qt = qy * Quat.FromAxisAngle(Vec3.UnitY, -(pitch + _pitch));
        // the middle between the two ends' heights, but (the pitch eased in lags a change) neither end higher than it
        // wants: a front foot going up a step must not lift the hind hips off their feet before the body tilts
        double sp = P.Hip.X * Math.Sin(pitch), zc = Math.Min((hF + hH) / 2, Math.Min(hF - sp, hH + sp));
        target = new Vec3(_targetXY.X + _lean.X, _targetXY.Y + _lean.Y, zc - P.Hip.Z * Math.Cos(pitch));
        if (_pitch > 0)
        {
            // sitting: the body pitches nose up about its hind hips, which stay where they stood but sink to
            // SitHeight; the front hips rise and the front legs stand straighter
            double s01 = _pitch / P.SitPitch;
            var rear = new Vec3(-P.Hip.X, 0, P.Hip.Z);
            Vec3 o = Mat3.FromQuat(qp) * rear - Mat3.FromQuat(qt) * rear;
            target += new Vec3(o.X, o.Y, o.Z - s01 * (P.StandHeight - P.SitHeight));
        }
    }

    /// <summary>Hip height wanted at one end of the body (legs <paramref name="first"/> and the next): as near the
    /// standing height over its feet as both of them allow; NaN if neither foot is down or stepping.</summary>
    private double EndHeight(int first, int leg, Vec3 spot, bool face)
    {
        QuadrupedParams P = Params;
        double sum = 0, hi = double.MinValue, lo = double.MaxValue;
        int n = 0;
        for (int j = first; j < first + 2; j++)
        {
            QuadrupedLeg l = Legs[j];
            Vec3 f;
            bool fc;
            if (j == leg) { f = spot; fc = face; }
            else if (l.Phase == LegPhase.Free) continue;
            else { f = l.Phase == LegPhase.Swing ? l.SwingTo : l.Foot; fc = l.Face is not null; }
            // (a foot against a face may be a little above its hip: the leg reaches forward and up)
            sum += f.Z + (fc ? FaceClear : P.StandHeight);
            hi = Math.Max(hi, f.Z + (fc ? -0.12 : 0.08));
            // (no higher than the leg reaches from where the hip is now: a foot far behind or aside, on a slope say,
            // lets that end of the body sink rather than pull the foot off)
            Vec3 hip = Position + Mat3.FromQuat(Attitude) * l.Hip;
            double h = new Vec2(f.X - hip.X, f.Y - hip.Y).Length, r = ReachLimit * P.MaxReach;
            double top = fc ? 0.2 : Math.Min(0.22, Math.Sqrt(Math.Max(0, r * r - h * h)));
            lo = Math.Min(lo, f.Z + top);
            n++;
        }
        if (n == 0) return double.NaN;
        return hi > lo ? (hi + lo) / 2 : MathUtil.Clamp(sum / n, hi, lo);
    }

    // ---------------------------------------------------------------- rearing up

    /// <summary>Looks straight ahead (at body height and low over the ground) for something to rear up against;
    /// plans where the front feet go: on top of it if it is low enough, else against its face.</summary>
    private void StartRear()
    {
        QuadrupedParams P = Params;
        var dir = new Vec3(Math.Cos(_targetYaw), Math.Sin(_targetYaw), 0);
        var left = new Vec3(-dir.Y, dir.X, 0);
        double g = (Legs[0].Foot.Z + Legs[1].Foot.Z) / 2;
        Vec3 nose = Nose;
        RayHit? hit = null;
        Vec3 o = default;
        foreach (double z in new[] { Position.Z, g + 0.05 })
        {
            o = new Vec3(nose.X, nose.Y, z);
            hit = _terrain.RayAll(o, dir, 0.35, null);
            if (hit is { } h && Math.Abs(h.Normal.Z) < 0.5) break;
            hit = null;
        }
        if (hit is not { } hh) return; // nothing to rear against: it just sits up
        Vec3 at = o + dir * hh.T;
        var n = new Vec3(hh.Normal.X, hh.Normal.Y, 0).Normalized();
        _rearHit = at;
        _rearDir = dir;
        double top = _terrain.TopAt(at.X + dir.X * 0.05, at.Y + dir.Y * 0.05);
        _rearFace = top - g <= 0.22 ? null : n;
        for (int k = 0; k < 2; k++)
        {
            double lat = Legs[k].Side * (P.Hip.Y + P.Splay);
            Vec3 p = at + left * lat;
            if (_rearFace is null)
            {
                p += dir * 0.05;
                _rearSpot[k] = new Vec3(p.X, p.Y, _terrain.TopAt(p.X, p.Y));
            }
            else _rearSpot[k] = new Vec3(p.X + n.X * 0.004, p.Y + n.Y * 0.004, g + 0.28);
        }
        _rearing = true;
    }
}
