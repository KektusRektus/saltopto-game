using System;
using System.Collections.Generic;
using System.Linq;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

public enum LegPhase { Stance, Swing }

/// <summary>One leg: where its foot is and what it pushes with.</summary>
public sealed class QuadrupedLeg
{
    /// <summary>Hip in the body frame.</summary>
    public Vec3 Hip { get; init; }
    public LegPhase Phase { get; internal set; } = LegPhase.Stance;
    /// <summary>Foot in the world (planted point in stance, on its arc in swing).</summary>
    public Vec3 Foot { get; internal set; }
    /// <summary>Force the leg puts on the body at the hip [N] (the ground pushes the foot with the same).</summary>
    public Vec3 Force { get; internal set; }
    /// <summary>The foot slid this tick (friction cone exceeded).</summary>
    public bool Slipping { get; internal set; }
    /// <summary>The foot is out of reach of the hip: the leg pushes nothing.</summary>
    public bool OutOfReach { get; internal set; }
    /// <summary>How much of its share of the weight the leg takes, 0..1: it unloads before lifting and loads up
    /// after touching down, so the weight moves over smoothly.</summary>
    public double Load { get; internal set; } = 1;
    internal bool Unloading;
    internal Vec3 SwingFrom, SwingTo;
    /// <summary>The loose object the foot stands on (-1: the ground) and the foot's point on it, in its frame.</summary>
    internal int On = -1;
    internal Vec3 OnLocal;
    /// <summary>The foot stands on a loose object (a crate, a stone).</summary>
    public bool OnProp => On >= 0;
    internal double SwingStart;
}

/// <summary>What the operator asks for: walk velocity in the body frame [m/s] and turn rate [rad/s].</summary>
public sealed class WalkerInput
{
    public Vec2 Velocity;
    public double TurnRate;
    /// <summary>How to walk: a careful crawl (one foot at a time, always over three) or a quick trot.</summary>
    public WalkerGait Gait = WalkerGait.Crawl;
    /// <summary>Sit on the hind legs with the nose up (to look over an obstacle); no walking meanwhile.</summary>
    public bool SitUp;
}

/// <summary>Crawl: one leg in the air at a time, the body always over the other three (statically stable, slow, for
/// rough ground and chosen footholds). Trot: the diagonal pairs step in turn (dynamically balanced, smooth and quick,
/// for even ground).</summary>
public enum WalkerGait { Crawl, Trot }

/// <summary>
/// A four-legged walker (new, not in the reference). The body is a rigid body with all six degrees of freedom; each
/// leg is one force carrier between hip and foot (see <see cref="QuadrupedParams"/>); its push acts on the body at
/// the foot point, so the body's height, tilt and sway come out of the foot forces and their lever arms. The firmware (balance and gait, on board) runs a body
/// target pose: the target walks at the commanded speed, sits <see cref="QuadrupedParams.StandHeight"/> over the
/// standing feet, level, and before each step leans over the three feet that stay down (crawl gait: one leg in the
/// air at a time). Each stance leg pushes its hip toward where it would be at the target pose, plus its share of the
/// weight; the push is cut to what a leg can do (only push, strength, friction, reach). Physics at 1 kHz.
/// For now the firmware uses the true body state (an estimator from IMU and leg odometry comes later).
/// </summary>
public sealed class Quadruped
{
    public const double Dt = 1e-3;
    private const double G = 9.81;

    private readonly ITerrain _terrain;
    private readonly IPropSupport? _props;
    private readonly Vec3 _inertia;
    private double _time, _fallT;
    private Vec2 _targetXY;
    private double _targetYaw;
    private int _gaitLeg = -1;
    private double _gaitT;
    private Vec2 _lean;
    private int _skipLeg = -1;
    private double _speed;
    private double _pitch;
    private int _trotPair = -1;
    private double _trotT;
    private Vec2 _leanRate;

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
    public bool Fallen { get; private set; }
    /// <summary>Down a rebar pit (body below the floor over a hole deeper than <see cref="Hopper.TrapDepth"/>).</summary>
    public bool Trapped { get; private set; }
    /// <summary>No foothold for the next step: the walker waits (does not walk on).</summary>
    public bool Stalled { get; private set; }
    public int Steps { get; private set; }
    /// <summary>Times a foot lost its footing (rolled or slid off a loose object).</summary>
    public int FootSlips { get; private set; }
    /// <summary>How far it has sat up, 0 (standing) .. 1 (sitting, nose up at <see cref="QuadrupedParams.SitPitch"/>).</summary>
    public double SitAmount => _pitch / Params.SitPitch;
    /// <summary>The middle of the body's front face, where its sensors look out from.</summary>
    public Vec3 Nose => Position + Mat3.FromQuat(Attitude) * new Vec3(Params.BodySize.X / 2, 0, 0);
    /// <summary>The gait in use (it follows <see cref="WalkerInput.Gait"/> between steps).</summary>
    public WalkerGait Gait { get; private set; }
    public double Time => _time;
    /// <summary>The body pose the firmware aims for (for the debug view).</summary>
    public Vec3 TargetPosition { get; private set; }

    public void Reset(Vec2 spawn, double yaw)
    {
        double z0 = _terrain.Height(spawn.X, spawn.Y);
        Attitude = Quat.FromAxisAngle(Vec3.UnitZ, yaw);
        Position = new Vec3(spawn.X, spawn.Y, z0 + Params.StandHeight - Params.Hip.Z);
        Velocity = AngularVelocity = Vec3.Zero;
        Mat3 r = Mat3.FromQuat(Attitude);
        foreach (QuadrupedLeg l in Legs)
        {
            Vec3 hw = Position + r * (l.Hip + new Vec3(0, Math.Sign(l.Hip.Y) * Params.Splay, 0));
            l.Foot = new Vec3(hw.X, hw.Y, _terrain.TopAt(hw.X, hw.Y));
            l.Phase = LegPhase.Stance;
            l.Force = Vec3.Zero;
            l.Load = 1;
            l.Unloading = false;
            Plant(l);
        }
        _targetXY = spawn;
        _targetYaw = yaw;
        _gaitLeg = -1;
        _lean = new Vec2(0, 0);
        _speed = 0;
        _trotPair = -1;
        _pitch = 0;
        _leanRate = new Vec2(0, 0);
        Fallen = Trapped = Stalled = false;
        _fallT = 0;
        Steps = 0;
    }

    /// <summary>Advances by <paramref name="seconds"/> in 1 ms steps.</summary>
    public void Run(double seconds)
    {
        for (double t = 0; t < seconds - 1e-9; t += Dt) Step();
    }

    public void Step()
    {
        if (!Fallen && !Trapped) Walk();
        Physics();
        _time += Dt;
    }

    // ---------------------------------------------------------------- firmware: gait and body target

    private bool Walking => Math.Abs(Input.Velocity.X) + Math.Abs(Input.Velocity.Y) > 1e-3 || Math.Abs(Input.TurnRate) > 1e-3;

    private void Walk()
    {
        QuadrupedParams P = Params;
        // the gait changes only between steps
        bool between = _gaitLeg < 0 && _trotPair < 0;
        if (between) Gait = Input.Gait;
        // sitting up: only between steps, and no walking until it is back on its feet
        if ((Input.SitUp && between) || _pitch > 0)
        {
            double want = Input.SitUp ? P.SitPitch : 0;
            _pitch = Math.Abs(want - _pitch) < P.SitRate * Dt ? want : _pitch + Math.Sign(want - _pitch) * P.SitRate * Dt;
            _leanRate += (_lean * -(8.0 * 8.0) - _leanRate * (2 * 8.0)) * Dt;
            _lean += _leanRate * Dt;
            _speed = 0;
            return;
        }
        double vMax = Gait == WalkerGait.Trot ? P.TrotMaxSpeed : P.MaxSpeed;
        double vx = MathUtil.Clamp(Input.Velocity.X, -vMax, vMax), vy = MathUtil.Clamp(Input.Velocity.Y, -vMax, vMax) * 0.6;
        double wz = MathUtil.Clamp(Input.TurnRate, -P.MaxTurn, P.MaxTurn);
        // the target pose walks on but never runs more than 5 cm ahead of the body; stalled (no foothold ahead) it
        // still leans on as far as the feet allow, so it can shove something in its way until a foothold frees up
        if (_gaitLeg >= 0 || _trotPair >= 0 || Walking)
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

        if (_gaitLeg < 0)
        {
            // pick the leg farthest from where it should stand (a free gait: walking, turning or settling after)
            // but among the feet that need it, prefer one whose lifting needs little sideways lean from where the
            // body leans now (that gives the classic crawl order: two legs of one side, then two of the other)
            int pick = -1;
            double best = double.MinValue, minErr = Walking ? 0.01 : SettleError;
            Vec2 now = _targetXY + _lean;
            for (int i = 0; i < 4; i++)
            {
                double e = (Landing(i, vx, vy, wz) - new Vec2(Legs[i].Foot.X, Legs[i].Foot.Y)).Length;
                if (e <= minErr || i == _skipLeg) continue;
                var t3 = new Vec2[3];
                for (int j = 0, m = 0; j < 4; j++) if (j != i) t3[m++] = new Vec2(Legs[j].Foot.X, Legs[j].Foot.Y);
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
        double tShift = P.ShiftTime, tSwing = P.SwingTime;
        _gaitT += Dt;
        // lean: move the body target into the triangle of the three feet that stay down (shrunk toward its
        // centroid, so the weight is well inside), easing in over the shift
        var tri = new Vec2[3];
        for (int i = 0, m = 0; i < 4; i++) if (i != leg) tri[m++] = new Vec2(Legs[i].Foot.X, Legs[i].Foot.Y);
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
        if (L.Phase == LegPhase.Stance && !L.Unloading && !over && _gaitT >= 4 * tShift)
        {
            // the weight never got over the other three: lifting now would tip it, so try another leg
            _skipLeg = leg;
            _gaitLeg = -1;
            return;
        }
        if (L.Phase == LegPhase.Stance && !L.Unloading && _gaitT >= tShift && over)
        {
            Vec2 want = Landing(leg, vx, vy, wz);
            // never further from the hip (where it is now) than the leg can carry the body from
            Vec3 hipNow = Position + Mat3.FromQuat(Attitude) * L.Hip;
            Vec2 fromHip = want - new Vec2(hipNow.X, hipNow.Y);
            double reach = StepReach;
            if (fromHip.Length > reach) want = new Vec2(hipNow.X, hipNow.Y) + fromHip * (reach / fromHip.Length);
            Vec3? spot = FindFoothold(want, L.Foot);
            if (spot is null)
            {
                Stalled = true; // nowhere to step: stand and wait for another command
                _gaitLeg = -1;
                return;
            }
            Stalled = false;
            L.SwingTo = spot.Value;
            L.Unloading = true; // hand its weight to the other three first
        }
        if (L.Phase == LegPhase.Stance && L.Unloading && L.Load <= 0.02)
        {
            L.Unloading = false;
            L.SwingFrom = L.Foot;
            L.SwingStart = _time;
            L.Phase = LegPhase.Swing;
        }
        if (L.Phase == LegPhase.Swing)
        {
            SwingArc(L, tSwing);
            if (L.Phase == LegPhase.Stance) _gaitLeg = -1;
        }
    }

    /// <summary>Holds the body target back where a foot that stays down would end up too far from where it should
    /// stand under the body (its hip, splayed out): the gait has to catch up with a step first, so the walk slows to
    /// what the legs can keep up with and the support area keeps its shape.</summary>
    private void KeepFeetInReach()
    {
        QuadrupedParams P = Params;
        double lim = Leash * Math.Max(P.StepAhead, P.StepAside);
        double c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        for (int pass = 0; pass < 2; pass++)
            for (int i = 0; i < 4; i++)
            {
                QuadrupedLeg l = Legs[i];
                if (l.Phase != LegPhase.Stance || i == _gaitLeg) continue; // the stepping leg goes anyway
                Vec3 h = l.Hip + new Vec3(0, Math.Sign(l.Hip.Y) * P.Splay, 0);
                Vec2 home = _targetXY + new Vec2(c * h.X - s * h.Y, s * h.X + c * h.Y);
                Vec2 d = home - new Vec2(l.Foot.X, l.Foot.Y);
                double len = d.Length;
                if (len > lim) _targetXY -= d * ((len - lim) / len);
            }
    }

    /// <summary>The largest distance of a standing foot (not the stepping one) from its home spot, as a fraction of
    /// the leash.</summary>
    private double Drift()
    {
        QuadrupedParams P = Params;
        double lim = Leash * Math.Max(P.StepAhead, P.StepAside), worst = 0;
        double c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = Legs[i];
            if (l.Phase != LegPhase.Stance || i == _gaitLeg) continue;
            Vec3 h = l.Hip + new Vec3(0, Math.Sign(l.Hip.Y) * P.Splay, 0);
            Vec2 home = _targetXY + new Vec2(c * h.X - s * h.Y, s * h.X + c * h.Y);
            worst = Math.Max(worst, (home - new Vec2(l.Foot.X, l.Foot.Y)).Length / lim);
        }
        return worst;
    }

    /// <summary>How far a foot that stays down may get from its home spot, in step lengths.</summary>
    private const double Leash = 1.4;

    private static readonly int[][] Pairs = { new[] { 0, 3 }, new[] { 1, 2 } };

    /// <summary>Trot: a diagonal pair swings while the other stands, then they swap; in a short double support the
    /// landed pair takes the weight over while the next one hands it off. Feet land where the hip will be at
    /// mid-stance, so the body moves on at an even speed and stays over the line between the standing pair.</summary>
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
            double e0 = PairError(0, vx, vy, wz, lead), e1 = PairError(1, vx, vy, wz, lead);
            if (!Walking && Math.Max(e0, e1) < SettleError) return;
            if (!LiftPair(e0 >= e1 ? 0 : 1, vx, vy, wz, lead)) return;
        }
        _trotT += Dt;
        foreach (int i in Pairs[_trotPair])
        {
            QuadrupedLeg L = Legs[i];
            if (L.Phase != LegPhase.Swing) continue;
            SwingArc(L, ts);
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
                _trotPair = -1;
                if (go) LiftPair(next, vx, vy, wz, lead);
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
            QuadrupedLeg L = Legs[Pairs[pair][k]];
            Vec2 want = Landing(Pairs[pair][k], vx, vy, wz, lead);
            Vec3 hipNow = Position + Mat3.FromQuat(Attitude) * L.Hip;
            Vec2 fromHip = want - new Vec2(hipNow.X, hipNow.Y);
            if (fromHip.Length > StepReach) want = new Vec2(hipNow.X, hipNow.Y) + fromHip * (StepReach / fromHip.Length);
            if (FindFoothold(want, L.Foot) is not Vec3 spot)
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
            L.SwingFrom = L.Foot;
            L.SwingTo = spots[k];
            L.SwingStart = _time;
            L.Phase = LegPhase.Swing;
            L.Unloading = false;
        }
        _trotPair = pair;
        _trotT = 0;
        return true;
    }

    /// <summary>Moves a swinging foot along its arc; lands it at the end.</summary>
    private void SwingArc(QuadrupedLeg L, double tSwing)
    {
        double u = MathUtil.Clamp((_time - L.SwingStart) / tSwing, 0, 1);
        double sm = u * u * (3 - 2 * u);
        Vec3 a = L.SwingFrom, b = L.SwingTo;
        double lift = Params.StepHeight + Math.Max(0, b.Z - a.Z);
        L.Foot = a + (b - a) * sm + new Vec3(0, 0, lift * Math.Sin(Math.PI * u));
        if (u < 1) return;
        L.Foot = b;
        L.Phase = LegPhase.Stance;
        L.Load = 0;
        Steps++;
        Plant(L);
    }

    /// <summary>Notes what a foot that just came down stands on.</summary>
    private void Plant(QuadrupedLeg l)
    {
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
        if (_props.NormalAt(l.On, at).Z < 0.5)
        {
            l.On = -1;
            l.Foot = new Vec3(at.X, at.Y, _props.Ground.TopAt(at.X, at.Y));
            l.Slipping = true;
            FootSlips++;
            return;
        }
        l.Foot = at;
    }

    /// <summary>A foot this far from where it should stand is re-placed even with no command [m].</summary>
    private const double SettleError = 0.03;

    /// <summary>Time for a leg to take up or hand over its weight [s].</summary>
    private const double LoadTime = 0.08;

    /// <summary>How much a needed sideways lean counts against a leg when choosing which one steps [m/m].</summary>
    private const double LeanCost = 1.5;

    /// <summary>Where leg <paramref name="i"/> should land: under its hip at the pose the body will have half a stance
    /// after the touchdown.</summary>
    private Vec2 Landing(int i, double vx, double vy, double wz, double lead = -1)
    {
        QuadrupedParams P = Params;
        if (lead < 0) lead = P.SwingTime + 1.5 * (P.ShiftTime + P.SwingTime);
        double turn = MathUtil.Clamp(wz * lead, -0.35, 0.35), yawTd = _targetYaw + turn, c = Math.Cos(_targetYaw), s = Math.Sin(_targetYaw);
        // a step may put the foot at most StepAhead in front of (or behind) its hip: longer steps would bring the
        // hind feet up under the front ones and leave no support area
        // (an ellipse in the body frame: StepAhead along, StepAside across)
        double gx = vx * lead, gy = vy * lead, el = Math.Sqrt(gx * gx / (P.StepAhead * P.StepAhead) + gy * gy / (P.StepAside * P.StepAside));
        if (el > 1) { gx /= el; gy /= el; }
        Vec2 at = _targetXY + new Vec2(c * gx - s * gy, s * gx + c * gy);
        double cy = Math.Cos(yawTd), sy = Math.Sin(yawTd);
        Vec3 h = Legs[i].Hip + new Vec3(0, Math.Sign(Legs[i].Hip.Y) * P.Splay, 0);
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

    /// <summary>The wanted spot, or the nearest acceptable one within 12 cm.</summary>
    private Vec3? FindFoothold(Vec2 want, Vec3 from)
    {
        if (Footholds.Choose(want, from) is Vec3 v && Reachable(v)) return v;
        // a shorter step first (something in the way ahead), then spots around the wanted one
        var back = new Vec2(from.X, from.Y);
        for (double f = 0.75; f > 0.2; f -= 0.25)
            if (Footholds.Choose(back + (want - back) * f, from) is Vec3 u && Reachable(u)) return u;
        for (double r = 0.04; r <= 0.12 + 1e-9; r += 0.04)
            for (int k = 0; k < 8; k++)
            {
                double a = k * Math.PI / 4;
                if (Footholds.Choose(want + new Vec2(Math.Cos(a) * r, Math.Sin(a) * r), from) is Vec3 w && Reachable(w)) return w;
            }
        return null;
    }

    /// <summary>Farthest a new foothold may be from its hip, horizontally [m]: what the leg reaches at standing
    /// height, less a margin for the body to move on.</summary>
    private double StepReach => Math.Sqrt(Math.Max(0, Params.MaxReach * Params.MaxReach - Params.StandHeight * Params.StandHeight)) * 0.8;

    /// <summary>A foothold the leg can stand on: not far below or above the other feet.</summary>
    private bool Reachable(Vec3 p) => Math.Abs(p.Z - StanceZ()) < Params.StandHeight * 0.6;

    private Vec2 FeetCentre()
    {
        Vec2 c = new(0, 0);
        foreach (QuadrupedLeg l in Legs) c += new Vec2(l.Foot.X, l.Foot.Y) * 0.25;
        return c;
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
            foreach (int i in Enumerable.Range(0, 4)) if (!idx.Contains(i)) w[i] = 0;
        }
        double sum = 0;
        for (int i = 0; i < 4; i++) { w[i] = Math.Max(0, w[i]); sum += w[i]; }
        if (sum < 1e-9) foreach (int i in idx) w[i] = 1.0 / idx.Count;
        else for (int i = 0; i < 4; i++) w[i] /= sum;
        return w;
    }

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

    /// <summary>A stiff, damped push out of whatever a shell point is in, with some friction.</summary>
    private static Vec3 ShellForce(double depth, Vec3 n, Vec3 vRel)
    {
        double vn = Vec3.Dot(vRel, n), fn = Math.Max(0, 4000 * depth - 40 * vn);
        Vec3 vt = vRel - n * vn;
        double vl = vt.Length;
        Vec3 ft = vl > 1e-9 ? vt * (-Math.Min(0.6 * fn, 30 * vl) / vl) : Vec3.Zero;
        return n * fn + ft;
    }

    private double StanceZ()
    {
        double z = 0;
        int n = 0;
        foreach (QuadrupedLeg l in Legs)
            if (l.Phase == LegPhase.Stance) { z += l.Foot.Z; n++; }
        return n > 0 ? z / n : Position.Z - Params.StandHeight;
    }

    // ---------------------------------------------------------------- physics

    private void Physics()
    {
        QuadrupedParams P = Params;
        Mat3 R = Mat3.FromQuat(Attitude);
        Vec3 wWorld = R * AngularVelocity;
        Quat qy = Quat.FromAxisAngle(Vec3.UnitZ, _targetYaw), qt = qy * Quat.FromAxisAngle(Vec3.UnitY, -_pitch);
        var target = new Vec3(_targetXY.X + _lean.X, _targetXY.Y + _lean.Y, StanceZ() + P.StandHeight - P.Hip.Z);
        if (_pitch > 0)
        {
            // sitting: the body pitches nose up about its hind hips, which stay where they stood but sink to
            // SitHeight; the front hips rise and the front legs stand straighter
            double s01 = _pitch / P.SitPitch;
            var rear = new Vec3(-P.Hip.X, 0, P.Hip.Z);
            Vec3 o = Mat3.FromQuat(qy) * rear - Mat3.FromQuat(qt) * rear;
            target += new Vec3(o.X, o.Y, o.Z - s01 * (P.StandHeight - P.SitHeight));
        }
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
        int stance = 0;
        foreach (QuadrupedLeg l in Legs) if (l.Phase == LegPhase.Stance) stance++;
        foreach (QuadrupedLeg l in Legs)
            l.Load = l.Phase == LegPhase.Swing ? 0
                : MathUtil.Clamp(l.Load + (l.Unloading ? -Dt : Dt) / (Gait == WalkerGait.Trot ? P.TrotDouble : LoadTime), 0, 1);
        Vec3 force = new(0, 0, -P.BodyMass * G), torque = Vec3.Zero;
        bool active = !Fallen && !Trapped;
        double[] share = WeightShares(new Vec2(Position.X, Position.Y));
        for (int li = 0; li < 4; li++)
        {
            QuadrupedLeg l = Legs[li];
            l.Force = Vec3.Zero;
            l.Slipping = l.OutOfReach = false;
            if (l.Phase != LegPhase.Stance) continue;
            FollowProp(l);
            Vec3 arm = R * l.Hip, hip = Position + arm;
            Vec3 vHip = Velocity + Vec3.Cross(wWorld, arm);
            Vec3 leg = hip - l.Foot;
            double len = leg.Length;
            Vec3 f = Vec3.Zero;
            if (len > P.MaxReach) l.OutOfReach = true;
            else if (active)
            {
                Vec3 e = target + Rt * l.Hip - hip;
                f = new Vec3(P.StiffXY * e.X - P.DampXY * vHip.X, P.StiffXY * e.Y - P.DampXY * vHip.Y,
                    P.StiffZ * e.Z - P.DampZ * vHip.Z) * l.Load + new Vec3(0, 0, P.BodyMass * G * share[li]);
                if (rr > 1e-6) f += Vec3.Cross(tauAtt, l.Foot - Position) * (l.Load / rr);
                if (f.Length > P.Strength) f *= P.Strength / f.Length;
            }
            // a folded leg is a hard stop (the body sits on its knees), whatever the motors do
            if (len < P.MinReach && len > 1e-6) f += leg * ((P.MinReach - len) * 6000 / len) - vHip * 30;
            // the ground can only push, and only within the friction cone
            Vec3 n = l.On >= 0 ? _props!.NormalAt(l.On, l.Foot) : _terrain.Normal(l.Foot.X, l.Foot.Y);
            double fn = Vec3.Dot(f, n);
            if (fn <= 0) f = Vec3.Zero;
            else
            {
                Vec3 ft = f - n * fn;
                double lim = P.Friction * fn;
                if (ft.Length > lim)
                {
                    f = n * fn + ft * (lim / ft.Length);
                    l.Slipping = true;
                    // the foot slides with the hip a little
                    Vec3 slide = vHip - n * Vec3.Dot(vHip, n);
                    l.Foot += slide * Dt;
                    if (l.On >= 0) l.OnLocal = _props!.ToLocal(l.On, l.Foot);
                }
            }
            l.Force = f;
            force += f;
            if (l.On >= 0) _props!.Push(l.On, l.Foot, -f); // the foot pushes the object back
            // the leg is massless and its joint motors push against the body, so the body gets the ground's push
            // as if it acted at the foot (a force at the hip alone would need a free ball joint there)
            torque += Vec3.Cross(l.Foot - Position, f);
        }
        // the shell hits the ground (a fall, or over a hole)
        Vec3 s = P.BodySize * 0.5;
        for (int c = 0; c < 8; c++)
        {
            Vec3 arm = R * new Vec3((c & 1) == 0 ? s.X : -s.X, (c & 2) == 0 ? s.Y : -s.Y, (c & 4) == 0 ? s.Z : -s.Z);
            Vec3 p = Position + arm;
            double ground = _terrain.Height(p.X, p.Y), pen = ground - p.Z;
            if (pen <= 0) continue;
            // a corner deep under the ground came in sideways (a pit wall in the height map): not a 60 cm spring
            pen = Math.Min(pen, 0.02);
            Vec3 v = Velocity + Vec3.Cross(wWorld, arm);
            double fz = Math.Max(0, 4000 * pen - 40 * v.Z);
            Vec3 fc = new(-Math.Min(0.6 * fz, 30 * Math.Abs(v.X)) * Math.Sign(v.X), -Math.Min(0.6 * fz, 30 * Math.Abs(v.Y)) * Math.Sign(v.Y), fz);
            force += fc;
            torque += Vec3.Cross(arm, fc);
        }
        // the shell against what stands on the ground (fixed things, loose objects): points over its whole surface
        for (int k = 0; k < ShellPoints.Length; k++)
        {
            Vec3 arm = R * new Vec3(ShellPoints[k].X * s.X, ShellPoints[k].Y * s.Y, ShellPoints[k].Z * s.Z);
            Vec3 p = Position + arm, v = Velocity + Vec3.Cross(wWorld, arm);
            double depth = 0;
            Vec3 n = Vec3.UnitZ;
            int prop = _props is null ? -1 : _props.Penetration(p, out depth, out n);
            if (prop < 0)
            {
                // fixed things only (the floor is done above): a point above the height map but inside something
                if (p.Z <= _terrain.Height(p.X, p.Y) + 0.005 || (_props?.Ground ?? _terrain).Contact(p) is not { } c) continue;
                depth = c.Depth;
                n = c.Normal;
            }
            else v -= _props!.PointVelocity(prop, p);
            Vec3 fc = ShellForce(Math.Min(depth, 0.02), n, v);
            force += fc;
            torque += Vec3.Cross(arm, fc);
            if (prop >= 0) _props!.Push(prop, p, -fc);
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

        // falls and traps
        Vec3 up = Mat3.FromQuat(Attitude) * Vec3.UnitZ;
        double tilt = Math.Acos(MathUtil.Clamp(up.Z, -1, 1));
        if (!Fallen && tilt > 50 * MathUtil.Deg) { _fallT += Dt; if (_fallT > 0.3) Fallen = true; }
        else if (!Fallen) _fallT = 0;
        if (!Trapped && Position.Z < 0 && _terrain.Height(Position.X, Position.Y) < -Hopper.TrapDepth) Trapped = true;
    }

    /// <summary>Where the knee of <paramref name="leg"/> is (two equal segments; knees point backward on the front
    /// legs and forward on the hind legs). For drawing.</summary>
    public Vec3 Knee(int leg)
    {
        QuadrupedLeg l = Legs[leg];
        Mat3 R = Mat3.FromQuat(Attitude);
        Vec3 hip = Position + R * l.Hip, d = l.Foot - hip;
        double len = d.Length, half = Math.Min(len / 2, Params.Segment);
        Vec3 axis = d * (1 / Math.Max(len, 1e-6));
        Vec3 fwd = R * new Vec3(l.Hip.X > 0 ? -1 : 1, 0, 0);
        Vec3 bend = fwd - axis * Vec3.Dot(fwd, axis);
        bend = bend.Length < 1e-6 ? R * Vec3.UnitZ : bend.Normalized();
        return hip + d * 0.5 + bend * Math.Sqrt(Math.Max(0, Params.Segment * Params.Segment - half * half));
    }
}
