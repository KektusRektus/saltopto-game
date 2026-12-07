using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>What the operator asks for: walk velocity in the body frame [m/s] and turn rate [rad/s].</summary>
public sealed class WalkerInput
{
    public Vec2 Velocity;
    public double TurnRate;
    /// <summary>How to walk: a careful crawl (one foot at a time, always over three) or a quick trot.</summary>
    public WalkerGait Gait = WalkerGait.Crawl;
    /// <summary>Sit on the hind legs with the nose up (to look over an obstacle); no walking meanwhile.</summary>
    public bool SitUp;
    /// <summary>Rear up: put the front feet up on what is right ahead (on top of a low box, or against a wall or a
    /// tall box) and raise the front; no walking meanwhile.</summary>
    public bool RearUp;
}

/// <summary>Crawl: one leg in the air at a time, the body always over the other three (statically stable, slow, for
/// rough ground and chosen footholds). Trot: the diagonal pairs step in turn (dynamically balanced, smooth and quick,
/// for even ground). Auto: the gait mixer chooses (and limits the trot) by the speed asked for, the ground ahead and
/// how steady the body is; <see cref="Quadruped.Gait"/> says which it walks.</summary>
public enum WalkerGait { Crawl, Trot, Auto }

/// <summary>
/// A four-legged walker (new, not in the reference). The body is a rigid body with all six degrees of freedom. A leg
/// has joint limits (abduction, hip swing, knee: see <see cref="LegKinematics"/>) but no simulated joint torques: a
/// standing leg is one force carrier between hip and foot, a spring-damper pulling the hip toward where it should be
/// at the target pose plus its share of the weight, cut to what a leg can do (only push, strength, friction cone);
/// its push acts on the body at the foot. A foot outside the joint limits is let go: the leg becomes free, drives its
/// foot to where it is told and pushes on whatever it meets (that is how a fallen walker levers itself back up).
/// Knees and the body shell bump into the ground, fixed things and loose objects. Physics at 1 kHz.
/// The firmware (gait, balance, getting up; on board) is in the other parts of this class. For now it uses the true
/// body state (an estimator from IMU and leg odometry comes later).
/// </summary>
public sealed partial class Quadruped
{
    public const double Dt = 1e-3;
    private const double G = 9.81;

    private readonly ITerrain _terrain;
    private readonly IPropSupport? _props;
    private readonly Vec3 _inertia;
    private double _time, _fallT;
    // the body MPC: its last plan of the standing feet's forces, when it was made and for which feet
    private readonly BodyMpc _mpc = new();
    /// <summary>The body MPC (for its statistics).</summary>
    public BodyMpc Mpc => _mpc;
    private readonly Vec3[] _mpcForce = new Vec3[4];
    private readonly MpcContact[] _mpcContacts = new MpcContact[4];
    private double _mpcT = double.NegativeInfinity;
    private int _mpcFeet = -1;
    private bool _mpcOk;
    private Vec3 _lastTarget, _vTarget;
    private double _lastYaw, _wTarget;

    public Quadruped(QuadrupedParams p, ITerrain terrain, IFootholds footholds, Vec2 spawn, double yaw = 0)
    {
        Params = p;
        _terrain = terrain;
        _props = terrain as IPropSupport;
        Footholds = footholds;
        Vec3 s = p.BodySize;
        double m = p.BodyMass;
        _inertia = new Vec3(m / 12 * (s.Y * s.Y + s.Z * s.Z), m / 12 * (s.X * s.X + s.Z * s.Z), m / 12 * (s.X * s.X + s.Y * s.Y));
        Vec3 h = p.Hip;
        Legs = new[]
        {
            new QuadrupedLeg { Hip = new(h.X, h.Y, h.Z) }, new QuadrupedLeg { Hip = new(h.X, -h.Y, h.Z) },
            new QuadrupedLeg { Hip = new(-h.X, h.Y, h.Z) }, new QuadrupedLeg { Hip = new(-h.X, -h.Y, h.Z) },
        };
        Reset(spawn, yaw);
    }

    public QuadrupedParams Params { get; }
    public IFootholds Footholds { get; set; }
    public WalkerInput Input { get; } = new();
    /// <summary>FL, FR, HL, HR.</summary>
    public QuadrupedLeg[] Legs { get; }
    public Vec3 Position { get; private set; }
    public Vec3 Velocity { get; private set; }
    public Quat Attitude { get; private set; }
    /// <summary>Body frame [rad/s].</summary>
    public Vec3 AngularVelocity { get; private set; }
    /// <summary>Tipped over (more than 45° off the pose it wanted for 0.3 s); it tries to get up by itself.</summary>
    public bool Fallen { get; private set; }
    /// <summary>Times it has got back up after a fall.</summary>
    public int Recoveries { get; private set; }
    /// <summary>Down a rebar pit (body below the floor over a hole deeper than <see cref="Hopper.TrapDepth"/>).</summary>
    public bool Trapped { get; private set; }
    /// <summary>No foothold for the next step: the walker waits (does not walk on).</summary>
    public bool Stalled { get; private set; }
    public int Steps { get; private set; }
    /// <summary>Times a foot lost its footing (rolled or slid off a loose object, or out of the leg's reach).</summary>
    public int FootSlips { get; private set; }
    /// <summary>The middle of the body's front face, where its sensors look out from.</summary>
    public Vec3 Nose => Position + Mat3.FromQuat(Attitude) * new Vec3(Params.BodySize.X / 2, 0, 0);
    public double Time => _time;
    /// <summary>The body pose the firmware aims for (for the debug view).</summary>
    public Vec3 TargetPosition { get; private set; }

    public void Reset(Vec2 spawn, double yaw)
    {
        double z0 = _terrain.TopAt(spawn.X, spawn.Y);
        Attitude = Quat.FromAxisAngle(Vec3.UnitZ, yaw);
        Position = new Vec3(spawn.X, spawn.Y, z0 + Params.StandHeight - Params.Hip.Z);
        Velocity = AngularVelocity = Vec3.Zero;
        Mat3 r = Mat3.FromQuat(Attitude);
        foreach (QuadrupedLeg l in Legs)
        {
            Vec3 hw = Position + r * (l.Hip + new Vec3(0, l.Side * Params.Splay, 0));
            l.Foot = new Vec3(hw.X, hw.Y, _terrain.TopAt(hw.X, hw.Y));
            l.Phase = LegPhase.Stance;
            l.Force = Vec3.Zero;
            l.Load = 1;
            l.Unloading = false;
            l.Face = null;
            Plant(l);
        }
        ResetFirmware(spawn, yaw);
        _mpcT = double.NegativeInfinity;
        _mpcFeet = -1;
        _vTarget = Vec3.Zero;
        _lastTarget = new Vec3(spawn.X, spawn.Y, Position.Z);
        _lastYaw = yaw;
        _wTarget = 0;
        Fallen = Trapped = Stalled = false;
        _fallT = 0;
        Steps = 0;
    }

    /// <summary>Debug and tests: drops the walker on the ground at <paramref name="at"/> lying in the given attitude
    /// (on its side, on its back), legs free.</summary>
    public void Topple(Vec2 at, Quat attitude)
    {
        Attitude = attitude.Normalized();
        Mat3 r = Mat3.FromQuat(Attitude);
        // low enough that the lowest corner of the shell just touches
        Vec3 s = Params.BodySize * 0.5;
        double low = 0;
        for (int c = 0; c < 8; c++)
            low = Math.Min(low, (r * new Vec3((c & 1) == 0 ? s.X : -s.X, (c & 2) == 0 ? s.Y : -s.Y, (c & 4) == 0 ? s.Z : -s.Z)).Z);
        Position = new Vec3(at.X, at.Y, _terrain.Height(at.X, at.Y) - low + 0.005);
        Velocity = AngularVelocity = Vec3.Zero;
        foreach (QuadrupedLeg l in Legs) LetGo(l, LegKinematics.FromAngles(0, 0, Params.StandHeight, l.Side));
        Fall();
    }

    /// <summary>Debug: a sudden push (velocity change [m/s], spin change in the world frame [rad/s]).</summary>
    public void Shove(Vec3 dv, Vec3 dw)
    {
        Velocity += dv;
        AngularVelocity += Mat3.FromQuat(Attitude).TransposeMultiply(dw);
    }

    /// <summary>Advances by <paramref name="seconds"/> in 1 ms steps.</summary>
    public void Run(double seconds)
    {
        for (double t = 0; t < seconds - 1e-9; t += Dt) Step();
    }

    public void Step()
    {
        if (Fallen && !Trapped) Righting();
        else if (!Trapped) Walk();
        Physics();
        _time += Dt;
    }

    // ---------------------------------------------------------------- physics

    private void Physics()
    {
        QuadrupedParams P = Params;
        Mat3 R = Mat3.FromQuat(Attitude);
        Vec3 wWorld = R * AngularVelocity;
        BodyTarget(out Vec3 target, out Quat qt);
        TargetPosition = target;
        Mat3 Rt = Mat3.FromQuat(qt);
        // attitude: a PD torque toward the target attitude (yaw is left mostly to the hip springs), made by the
        // standing feet with the least force (each pushes sideways to its lever arm); on two feet this is what
        // keeps the body from rolling over the line between them
        Quat qe = qt * new Quat(Attitude.W, -Attitude.X, -Attitude.Y, -Attitude.Z);
        Vec3 err = new Vec3(qe.X, qe.Y, qe.Z) * (qe.W < 0 ? -2 : 2);
        err = new Vec3(err.X, err.Y, err.Z * 0.3);
        Vec3 tauAtt = (err * P.AttitudeStiff - wWorld * P.AttitudeDamp) * (Gait == WalkerGait.Trot ? 1 : P.CrawlAttitude);
        double rr = 0;
        foreach (QuadrupedLeg l in Legs) if (l.Phase == LegPhase.Stance) { Vec3 rv = l.Foot - Position; rr += l.Load * Vec3.Dot(rv, rv); }
        foreach (QuadrupedLeg l in Legs)
            l.Load = l.Phase != LegPhase.Stance ? 0
                : MathUtil.Clamp(l.Load + (l.Unloading ? -Dt : Dt) / (Gait == WalkerGait.Trot ? P.TrotDouble : LoadTime), 0, 1);
        Vec3 force = new(0, 0, -P.BodyMass * G), torque = Vec3.Zero;
        bool active = !Fallen && !Trapped;
        // how fast the target moves (the MPC tracks the motion, not just the spot)
        _vTarget += ((target - _lastTarget) * (1 / Dt) - _vTarget) * (Dt / 0.05);
        _lastTarget = target;
        double yawT = qt.Yaw, dy = Math.Atan2(Math.Sin(yawT - _lastYaw), Math.Cos(yawT - _lastYaw));
        _wTarget += (dy / Dt - _wTarget) * (Dt / 0.05);
        _lastYaw = yawT;
        // the MPC carries the trot (a dynamic gait: two feet down, the body falling between them); the crawl is
        // quasi-static and its lean expects each foot to carry its geometric share, which the springs give and the
        // MPC (free to load any foot) does not
        _mpcOk = active && P.UseMpc && Gait == WalkerGait.Trot && !_rearing && PlanForces(R, wWorld, target, qt);
        double[] share = WeightShares(new Vec2(Position.X, Position.Y));
        for (int li = 0; li < 4; li++)
        {
            QuadrupedLeg l = Legs[li];
            l.Force = Vec3.Zero;
            l.Slipping = l.OutOfReach = l.Touching = false;
            Vec3 arm = R * l.Hip, hip = Position + arm;
            Vec3 vHip = Velocity + Vec3.Cross(wWorld, arm);
            if (l.Phase == LegPhase.Stance)
            {
                FollowProp(l);
                Vec3 rb = R.TransposeMultiply(l.Foot - hip);
                // (stretched out a little past its reach it only stops pushing and the body sinks onto it; the gait
                // steps it soon)
                if (!LegKinematics.InLimits(P, rb.Length > P.MaxReach ? rb * (P.MaxReach / rb.Length) : rb, l.Side, 0.04)
                    || rb.Length > 1.04 * P.MaxReach)
                {
                    if (l.Unloading && l.Load < 0.5 && EarlyLiftOk(li))
                    {
                        // a leg handing its load off when the body leans away from it: it steps now (its foothold
                        // is chosen), a little early, instead of losing its foot
                        Lift(l);
                        continue;
                    }
                    // the joints cannot hold the foot there any more: the leg lets it go
                    l.OutOfReach = true;
                    LetGo(l, rb);
                    FootSlips++;
                }
                else StanceLeg(l, li, hip, vHip, target, Rt, tauAtt, rr, share[li], active, ref force, ref torque);
            }
            if (l.Phase == LegPhase.Swing)
            {
                // a swing the body has fallen away from: the leg cannot follow the planned arc
                // the swinging foot goes where the joints let it; far off its path (the body has fallen away from it)
                // the leg gives the step up
                Vec3 rs = R.TransposeMultiply(l.Foot - hip);
                if (!LegKinematics.InLimits(P, rs, l.Side))
                {
                    Vec3 rc = LegKinematics.Clamp(P, rs, l.Side);
                    if ((rc - rs).Length > 0.05)
                    {
                        l.Replacing = false;
                        LetGo(l, rs);
                    }
                    else l.Foot = hip + R * rc;
                }
                if (l.Phase == LegPhase.Swing) ClearOut(l);
            }
            if (l.Phase == LegPhase.Free) FreeLeg(l, R, hip, vHip, ref force, ref torque);
            // the knee bumps into things too
            Vec3 knee = hip + R * LegKinematics.Knee(P, R.TransposeMultiply(l.Foot - hip), l.Side, l.Front);
            // (getting up, the legs are folded about in odd ways; their knees are left out)
            if (!Fallen) Bump(knee, Velocity + Vec3.Cross(wWorld, knee - Position), ref force, ref torque, floor: true);
        }
        // the shell hits the ground (a fall, or over a hole): the corners against the height map
        Vec3 s = P.BodySize * 0.5;
        for (int c = 0; c < 8; c++)
        {
            Vec3 arm = R * new Vec3((c & 1) == 0 ? s.X : -s.X, (c & 2) == 0 ? s.Y : -s.Y, (c & 4) == 0 ? s.Z : -s.Z);
            Vec3 p = Position + arm;
            double pen = _terrain.Height(p.X, p.Y) - p.Z;
            if (pen <= 0) continue;
            // a corner deep under the ground came in sideways (a pit wall in the height map): not a 60 cm spring
            pen = Math.Min(pen, 0.02);
            Vec3 fc = ShellForce(pen, Vec3.UnitZ, Velocity + Vec3.Cross(wWorld, arm));
            force += fc;
            torque += Vec3.Cross(arm, fc);
        }
        // the ridge on top against the ground too
        for (int k = -1; k <= 1; k++)
        {
            Vec3 arm = R * new Vec3(k * s.X, 0, s.Z + P.ShellRidge);
            Vec3 p = Position + arm;
            double pen = _terrain.Height(p.X, p.Y) - p.Z;
            if (pen <= 0) continue;
            Vec3 fc = ShellForce(Math.Min(pen, 0.02), Vec3.UnitZ, Velocity + Vec3.Cross(wWorld, arm));
            force += fc;
            torque += Vec3.Cross(arm, fc);
        }
        // ... and against fixed things and loose objects: points over its whole surface
        for (int k = 0; k < ShellPoints.Length; k++)
        {
            Vec3 arm = R * new Vec3(ShellPoints[k].X * s.X, ShellPoints[k].Y * s.Y, ShellPoints[k].Z * s.Z);
            Bump(Position + arm, Velocity + Vec3.Cross(wWorld, arm), ref force, ref torque);
        }
        // integrate (semi-implicit Euler; Euler's equations in the body frame)
        Velocity += force * (Dt / P.BodyMass);
        Position += Velocity * Dt;
        Vec3 tb = R.TransposeMultiply(torque), w = AngularVelocity, I = _inertia;
        Vec3 Iw = new(I.X * w.X, I.Y * w.Y, I.Z * w.Z), gyro = Vec3.Cross(w, Iw);
        w += new Vec3((tb.X - gyro.X) / I.X, (tb.Y - gyro.Y) / I.Y, (tb.Z - gyro.Z) / I.Z) * Dt;
        // the explicit gyroscopic term blows up past this; a tumbling 1.5 kg box never spins faster anyway
        if (w.Length > 60) w *= 60 / w.Length;
        AngularVelocity = w;
        Attitude = Attitude.Integrate(w, Dt);

        // falls (far off the attitude it wanted, not just tilted: rearing up is on purpose) and traps
        Vec3 up = Mat3.FromQuat(Attitude) * Vec3.UnitZ, upWant = Rt * Vec3.UnitZ;
        double off = Math.Acos(MathUtil.Clamp(Vec3.Dot(up, upWant), -1, 1));
        if (!Fallen && off > 45 * MathUtil.Deg) { _fallT += Dt; if (_fallT > 0.3) Fall(); }
        else if (!Fallen) _fallT = 0;
        if (!Trapped && Position.Z < 0 && _terrain.Height(Position.X, Position.Y) < -Hopper.TrapDepth) Trapped = true;
    }

    private void StanceLeg(QuadrupedLeg l, int li, Vec3 hip, Vec3 vHip, Vec3 target, Mat3 Rt, Vec3 tauAtt, double rr, double share,
        bool active, ref Vec3 force, ref Vec3 torque)
    {
        QuadrupedParams P = Params;
        Vec3 leg = hip - l.Foot;
        double len = leg.Length;
        Vec3 f = Vec3.Zero;
        if (active && _mpcOk)
        {
            // the planned force (a leg stretched past what it may hold has been let go before this)
            f = _mpcForce[li];
        }
        else if (active)
        {
            Vec3 e = target + Rt * l.Hip - hip;
            f = new Vec3(P.StiffXY * e.X - P.DampXY * vHip.X, P.StiffXY * e.Y - P.DampXY * vHip.Y,
                P.StiffZ * e.Z - P.DampZ * vHip.Z) * l.Load + new Vec3(0, 0, P.BodyMass * G * share);
            if (rr > 1e-6) f += Vec3.Cross(tauAtt, l.Foot - Position) * (l.Load / rr);
        }
        // the ground can only push, and only within the friction cone
        Vec3 n = l.Face ?? (l.On >= 0 ? _props!.NormalAt(l.On, l.Foot) : GroundNormal(l.Foot));
        if (active && _mpcOk)
        {
            // the solver meets the friction pyramid only to its tolerance: keep the plan safely inside the cone, so
            // an almost-sliding foot does not creep a little every step
            double fn0 = Vec3.Dot(f, n);
            Vec3 ft0 = f - n * fn0;
            double lim0 = 9 * P.Friction * Math.Max(fn0, 0);
            if (ft0.Length > lim0) f = n * fn0 + ft0 * (lim0 / ft0.Length);
        }
        if (l.Face is not null && active && !_mpcOk)
        {
            // a foot against a wall presses into it hard enough for friction to hold what it carries
            double fn0 = Vec3.Dot(f, n);
            double need = (f - n * fn0).Length / (0.8 * P.Friction);
            if (fn0 < need) f += n * (need - fn0);
        }
        if (f.Length > P.Strength) f *= P.Strength / f.Length;
        // a folded leg is a hard stop (the body sits on its knees), whatever the motors do
        if (len < P.MinReach && len > 1e-6) f += leg * ((P.MinReach - len) * 6000 / len) - vHip * 30;
        double fn = Vec3.Dot(f, n);
        if (fn <= 0) f = Vec3.Zero;
        else
        {
            Vec3 ft = f - n * fn;
            double lim = P.Friction * fn;
            if (ft.Length > lim)
            {
                f = n * fn + ft * (lim / ft.Length);
                // (an unloaded foot pushed a hair sideways just rests: no slide for less than a few grams)
                if (ft.Length - lim > 0.005 * P.BodyMass * G)
                {
                    l.Slipping = true;
                    // the foot slides with the hip a little
                    Vec3 slide = vHip - n * Vec3.Dot(vHip, n);
                    l.Foot += slide * Dt;
                    if (l.On >= 0) l.OnLocal = _props!.ToLocal(l.On, l.Foot);
                }
            }
        }
        l.Force = f;
        l.Touching = true;
        force += f;
        if (l.On >= 0) _props!.Push(l.On, l.Foot, -f); // the foot pushes the object back
        // the leg is massless and its joint motors push against the body, so the body gets the ground's push
        // as if it acted at the foot (a force at the hip alone would need a free ball joint there)
        torque += Vec3.Cross(l.Foot - Position, f);
    }

    /// <summary>
    /// Plans the standing feet's forces with the body MPC, again every <see cref="QuadrupedParams.MpcPeriod"/> or as
    /// soon as a foot comes down or lifts. The reference is the gait's target pose moving at its speed; each foot's
    /// strength over the horizon follows the gait (a foot handing its load off pushes less and less, a swinging one
    /// from when it lands). False if there is nothing to plan or the plan failed (the hip springs take over).
    /// </summary>
    private bool PlanForces(Mat3 r, Vec3 wWorld, Vec3 target, Quat qt)
    {
        QuadrupedParams P = Params;
        int feet = 0;
        for (int i = 0; i < 4; i++) if (Legs[i].Phase == LegPhase.Stance) feet |= 1 << i;
        if (feet == 0) return false;
        if (feet == _mpcFeet && _time - _mpcT < P.MpcPeriod - 1e-9) return _mpcOk;
        _mpcFeet = feet;
        double since = _time - _mpcT;
        _mpcT = _time;
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            ref MpcContact c = ref _mpcContacts[i];
            if (c.FMax is null || c.FMax.Length != _mpc.Horizon) c.FMax = new double[_mpc.Horizon];
            c.Foot = l.Phase == LegPhase.Swing ? l.SwingTo : l.Foot;
            c.Normal = l.Phase == LegPhase.Swing ? l.SwingFace ?? GroundNormal(l.SwingTo)
                : l.Face ?? (l.On >= 0 ? _props!.NormalAt(l.On, l.Foot) : GroundNormal(l.Foot));
            c.Mu = 0.6 * P.Friction; // a pyramid: along its diagonal it allows √2 times this, still inside the cone
            bool reach = (l.Foot - (Position + r * l.Hip)).Length <= 1.04 * P.MaxReach;
            for (int k = 0; k < _mpc.Horizon; k++)
                c.FMax[k] = l.Phase == LegPhase.Stance && !reach ? 0 : P.Strength * PlannedLoad(l, k * _mpc.Step);
        }
        // the attitude to reach, as a rotation vector from the current one (world frame)
        Quat qe = qt * new Quat(Attitude.W, -Attitude.X, -Attitude.Y, -Attitude.Z);
        Vec3 theta = new Vec3(qe.X, qe.Y, qe.Z) * (qe.W < 0 ? -2 : 2);
        // (a big turn, rearing up say, is made a bit at a time: the plan is linear about the current attitude)
        if (theta.Length > 0.3) theta *= 0.3 / theta.Length;
        return _mpc.Solve(P.BodyMass, _inertia, r, Position, Velocity, wWorld, target, _vTarget, theta, new Vec3(0, 0, _wTarget), _mpcContacts, _mpcForce, since);
    }

    /// <summary>A free leg drives its foot toward its command (at <see cref="QuadrupedParams.FreeSpeed"/>); where
    /// that would be inside something, the foot stays on the surface and the leg pushes, like a stiff spring.</summary>
    private void FreeLeg(QuadrupedLeg l, Mat3 R, Vec3 hip, Vec3 vHip, ref Vec3 force, ref Vec3 torque)
    {
        QuadrupedParams P = Params;
        // the joints turn toward the command (each at its own pace, so the foot sweeps the way the leg swings,
        // not straight through the ground)
        var (a0, s0, d0) = LegKinematics.Joints(P, LegKinematics.Clamp(P, l.Command, l.Side), l.Side);
        var (a1, s1, d1) = LegKinematics.Joints(P, LegKinematics.Clamp(P, l.CommandWant, l.Side), l.Side);
        // (getting up, the legs extend slowly: a quick push would throw the body over)
        double turn = P.FreeSpeed / P.Segment * Dt, ext = P.FreeSpeed * Dt;
        // a big swing is made with the leg folded first, so the foot does not sweep through the ground under the body
        if (Math.Abs(a1 - a0) + Math.Abs(s1 - s0) > 1.0)
        {
            d1 = P.MinReach;
            if (d0 > P.MinReach + 0.03) turn = 0;
        }
        if (Fallen && !_kick)
        {
            turn *= 0.3;
            if (d1 > d0) ext *= 0.2;
        }
        a0 += MathUtil.Clamp(a1 - a0, -turn, turn);
        s0 += MathUtil.Clamp(s1 - s0, -turn, turn);
        d0 += MathUtil.Clamp(d1 - d0, -ext, ext);
        l.Command = LegKinematics.FromAngles(a0, s0, d0, l.Side);
        Vec3 want = hip + R * l.Command;
        int prop = Probe(want, out double depth, out Vec3 n);
        if (depth <= 0)
        {
            l.Foot = want;
            return;
        }
        // the foot stays on the surface (the leg gives); it pushes by how far it is driven in, up to its strength
        l.Foot = want + n * depth;
        depth = Math.Min(depth, 0.05);
        Vec3 v = prop >= 0 ? vHip - _props!.PointVelocity(prop, l.Foot) : vHip;
        double vn = Vec3.Dot(v, n), fn = MathUtil.Clamp(P.FreeStiff * depth - 30 * vn, 0, Fallen && !_kick ? 0.5 * P.Strength : P.Strength) * l.PushGain;
        Vec3 vt = v - n * vn;
        double vl = vt.Length;
        Vec3 f = n * fn + (vl > 1e-9 ? vt * (-Math.Min(P.Friction * fn, 40 * vl) / vl) : Vec3.Zero);
        l.Force = f;
        l.Touching = fn > 0;
        force += f;
        torque += Vec3.Cross(l.Foot - Position, f);
        if (prop >= 0) _props!.Push(prop, l.Foot, -f);
    }

    /// <summary>A swinging foot does not go through things: it is pushed back out to the surface.</summary>
    private void ClearOut(QuadrupedLeg l)
    {
        Probe(l.Foot, out double depth, out Vec3 n);
        if (depth > 0) l.Foot += n * Math.Min(depth, 0.05);
    }

    /// <summary>Lets a foot go: the leg becomes free and holds the foot where the joints allow, near where it was.</summary>
    private void LetGo(QuadrupedLeg l, Vec3 fromHip)
    {
        l.Phase = LegPhase.Free;
        l.PushGain = 1;
        l.Command = l.CommandWant = LegKinematics.Clamp(Params, fromHip, l.Side);
        l.Load = 0;
        l.On = -1;
        l.Face = null;
        l.Unloading = false;
    }

    /// <summary>What <paramref name="p"/> is inside (the ground, a fixed thing, a loose object: the deepest), how
    /// deep and which way out. Returns the loose object's index, or -1.</summary>
    private int Probe(Vec3 p, out double depth, out Vec3 normal)
    {
        depth = 0;
        normal = Vec3.UnitZ;
        int prop = -1;
        if ((_props?.Ground ?? _terrain).Contact(p) is { } c && c.Depth > 0)
        {
            depth = c.Depth;
            normal = c.Normal;
        }
        if (_props is not null && _props.Penetration(p, out double d, out Vec3 n) is int id and >= 0 && d > depth)
        {
            depth = d;
            normal = n;
            prop = id;
        }
        return prop;
    }

    /// <summary>The surface normal under a foot standing on the level: the face of a fixed thing it stands on (a
    /// tilted slab), else the height map's.</summary>
    private Vec3 GroundNormal(Vec3 foot) =>
        _terrain.Contact(foot - new Vec3(0, 0, 0.004)) is { } c && c.Normal.Z > 0.7 ? c.Normal : _terrain.Normal(foot.X, foot.Y);

    /// <summary>A point of the body (shell or knee) pressed into something gets pushed back out. The shell's
    /// contact with the floor is done by its corners against the height map, so <paramref name="floor"/> is false
    /// for it.</summary>
    private void Bump(Vec3 p, Vec3 v, ref Vec3 force, ref Vec3 torque, bool floor = false)
    {
        int prop = Probe(p, out double depth, out Vec3 n);
        if (depth <= 0) return;
        if (prop < 0 && !floor && p.Z <= _terrain.Height(p.X, p.Y) + 0.005) return;
        if (prop >= 0) v -= _props!.PointVelocity(prop, p);
        Vec3 fc = ShellForce(Math.Min(depth, 0.02), n, v);
        // a knee only bumps and slides off (the leg gives at its joints; a stiff knee would hang the body on every edge)
        if (floor && fc.Length > KneeForce) fc *= KneeForce / fc.Length;
        force += fc;
        torque += Vec3.Cross(p - Position, fc);
        if (prop >= 0) _props!.Push(prop, p, -fc);
    }

    /// <summary>Most a knee pushes back on what it bumps into [N].</summary>
    private const double KneeForce = 4;

    /// <summary>Points over the body's surface in half sizes: corners, edge middles and face middles.</summary>
    private static readonly Vec3[] ShellPoints = BuildShellPoints();

    private static Vec3[] BuildShellPoints()
    {
        var pts = new List<Vec3>();
        for (int x = -1; x <= 1; x++)
            for (int y = -1; y <= 1; y++)
                for (int z = -1; z <= 1; z++)
                    if (x != 0 || y != 0 || z != 0) pts.Add(new Vec3(x, y, z));
        return pts.ToArray();
    }

    /// <summary>A stiff, damped push out of whatever a point is in, with some friction.</summary>
    private static Vec3 ShellForce(double depth, Vec3 n, Vec3 vRel)
    {
        double vn = Vec3.Dot(vRel, n), fn = Math.Max(0, 4000 * depth - 40 * vn);
        Vec3 vt = vRel - n * vn;
        double vl = vt.Length;
        Vec3 ft = vl > 1e-9 ? vt * (-Math.Min(0.6 * fn, 30 * vl) / vl) : Vec3.Zero;
        return n * fn + ft;
    }

    /// <summary>How the weight is split over the stance feet so their pushes put no moment on the body: the
    /// smallest shares that sum to one and whose feet average to the body's centre (negative ones are dropped).</summary>
    private double[] WeightShares(Vec2 c)
    {
        var w = new double[4];
        var idx = new List<int>();
        for (int i = 0; i < 4; i++) if (Legs[i].Phase == LegPhase.Stance && Legs[i].Load > 1e-3) idx.Add(i);
        if (idx.Count == 0) return w;
        for (int round = 0; round < 3; round++)
        {
            if (idx.Count <= 2)
            {
                // one foot carries it all; two split it by where the body is along the line between them
                if (idx.Count == 1) { w[idx[0]] = 1; break; }
                Vec2 a = new(Legs[idx[0]].Foot.X, Legs[idx[0]].Foot.Y), b = new(Legs[idx[1]].Foot.X, Legs[idx[1]].Foot.Y), ab = b - a;
                double u = MathUtil.Clamp(((c.X - a.X) * ab.X + (c.Y - a.Y) * ab.Y) / Math.Max(1e-12, ab.X * ab.X + ab.Y * ab.Y), 0, 1);
                w[idx[0]] = 1 - u;
                w[idx[1]] = u;
                break;
            }
            // w = A^T (A A^T)^-1 b with rows A = [1; x; y], b = [1; cx; cy]
            double s1 = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
            foreach (int i in idx)
            {
                // relative to the body: b = [1; 0; 0]; weighted by the load (min sum of w²/load)
                double x = Legs[i].Foot.X - c.X, y = Legs[i].Foot.Y - c.Y, lw = Legs[i].Load;
                s1 += lw; sx += lw * x; sy += lw * y; sxx += lw * x * x; sxy += lw * x * y; syy += lw * y * y;
            }
            // first column of the inverse of [[s1,sx,sy],[sx,sxx,sxy],[sy,sxy,syy]]
            double c0 = sxx * syy - sxy * sxy, c1 = -(sx * syy - sxy * sy), c2 = sx * sxy - sxx * sy;
            double det = s1 * c0 + sx * c1 + sy * c2;
            double tr = sxx + syy;
            bool ok = Math.Abs(det) > 1e-6 * s1 * tr * tr; // not all on one line
            bool neg = false;
            foreach (int i in idx)
            {
                double x = Legs[i].Foot.X - c.X, y = Legs[i].Foot.Y - c.Y;
                w[i] = ok ? Legs[i].Load * (c0 + c1 * x + c2 * y) / det : 1.0 / idx.Count;
                if (w[i] < 0) neg = true;
            }
            if (!neg || idx.Count <= 1) break;
            // the body is outside the support area: drop the feet that would have to pull and split again
            idx.RemoveAll(i => w[i] < 0);
            for (int i = 0; i < 4; i++) if (!idx.Contains(i)) w[i] = 0;
        }
        double sum = 0;
        for (int i = 0; i < 4; i++) { w[i] = Math.Max(0, w[i]); sum += w[i]; }
        if (sum < 1e-9) foreach (int i in idx) w[i] = 1.0 / idx.Count;
        else for (int i = 0; i < 4; i++) w[i] /= sum;
        return w;
    }

    /// <summary>Where the knee of <paramref name="leg"/> is (for drawing).</summary>
    public Vec3 Knee(int leg)
    {
        QuadrupedLeg l = Legs[leg];
        Mat3 R = Mat3.FromQuat(Attitude);
        Vec3 hip = Position + R * l.Hip;
        return hip + R * LegKinematics.Knee(Params, R.TransposeMultiply(l.Foot - hip), l.Side, l.Front);
    }
}
