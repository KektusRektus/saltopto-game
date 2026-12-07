using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Creatures;

/// <summary>What the Thing is doing.</summary>
public enum ThingState
{
    /// <summary>Wanders from room to room; knows nothing.</summary>
    Roam,
    /// <summary>Heard a hop or saw light: goes to where it came from.</summary>
    Hunt,
    /// <summary>Has the robot in sight: keeps its distance, hides behind corners and peeks out.</summary>
    Stalk,
    /// <summary>Charges the robot (slowed while a sensor is on it).</summary>
    Attack,
    /// <summary>Dazzled by the strobe.</summary>
    Stunned,
    /// <summary>Runs away (after the strobe or after a hit), then leaves the robot alone for a while.</summary>
    Fleeing,
    /// <summary>Shot: a heap on the floor, for good.</summary>
    Dead,
}

/// <summary>
/// Whatever lives in the bunker. Started as a port of the reference's <c>class Thing</c> (walks the open cells to the
/// robot while nobody looks, knocks it over, jams the radio); the behaviour is now a state machine (docs/DECISIONS.md
/// 2026-12-07): it roams, hunts what it hears (hops) or sees (the LED, the laser, the strobe), stalks the robot from
/// cover and peeks out, ducks back when a sensor catches it, and only attacks after stalking for a while. After a hit or
/// the strobe it runs and keeps away for a long time. Own random stream.
/// </summary>
/// <summary>How dangerous a Thing is (the play setup's difficulty). 1 = the tuned values in <see cref="Thing"/>.</summary>
/// <param name="Speed">Scales every walking speed.</param>
/// <param name="Cooldown">Scales how long it leaves the robot alone: after the strobe, after a hit, and how long it
/// stalks before it attacks.</param>
public sealed record ThingParams(double Speed = 1.0, double Cooldown = 1.0);

public sealed class Thing
{
    public const double Radius = 0.2, Height = 1.5;
    public const double RoamSpeed = 0.3, HuntSpeed = 0.5, StalkSpeed = 0.45, AttackSpeed = 1.0, WatchedAttackSpeed = 0.3, FleeSpeed = 1.0;
    /// <summary>A sensor glimpse counts as being watched this long [s].</summary>
    public const double WatchHold = 0.6;
    public const double ReachDistance = 0.42, JamTime = 3;
    /// <summary>How far it sees the robot (line of sight) and hears a hop (half through walls) [m].</summary>
    public const double SightRange = 6.5, HearRange = 5.0;
    /// <summary>Strobe: frozen this long, then fleeing this long [s]; then no interest for <see cref="StrobeCooldown"/>.</summary>
    public const double StunTime = 1.5, FleeTime = 6, StrobeCooldown = 30;
    /// <summary>After a hit: running away, then no interest for this long [s].</summary>
    public const double HitFleeTime = 8, HitCooldown = 45;
    /// <summary>Stalk distances: it keeps between these from the robot [m].</summary>
    public const double StalkNear = 2.2, StalkFar = 4.5;
    /// <summary>How long before the planned contact it commits to an attack [s] (the game starts the attack music
    /// then, so its climax lands on the hit).</summary>
    public const double StrikeLead = 20;
    /// <summary>A robot this close makes it strike at once [m].</summary>
    public const double CorneredDistance = 0.9;

    private readonly Terrain _terrain;
    private readonly BunkerLevel _level;
    private readonly Rng _rng;
    private readonly int _prim;
    private int[]? _field;
    private Vec2 _fieldGoal = new(double.NaN, double.NaN);
    private double _fieldTime = -9;
    private double _stunUntil = -9, _fleeUntil = -9, _cooldownUntil = -9;
    private Vec2? _goal;
    private double _phaseUntil, _stalkSince, _lastSightTime = -9;
    private bool _peeking;
    private Vec2 _lastSeenRobot;

    /// <param name="reuse">Index of a "thing" prim left in the terrain by an earlier world (a robot reset keeps the
    /// level): moved here instead of adding another; -1 = add one.</param>
    public Thing(BunkerLevel level, Vec2 position, Rng rng, int reuse = -1, ThingParams? p = null)
    {
        Params = p ?? new ThingParams();
        _level = level;
        _terrain = level.Terrain;
        _rng = rng;
        var c = new Vec3(position.X, position.Y, Height / 2);
        if (reuse >= 0)
        {
            _prim = reuse;
            _terrain.MovePrim(_prim, c);
        }
        else _prim = _terrain.AddCylinder(c, new Vec3(0, 0, 1), Radius, Height, Materials.Unknown, "thing");
        AttackAfter = (25 + 20 * _rng.NextDouble()) * Params.Cooldown;
    }

    public ThingParams Params { get; }
    public Vec3 Position => _terrain.Prims[_prim].Center;
    public double SeenTime { get; private set; } = -9;
    public int Attacks { get; private set; }
    /// <summary>Separate sightings (a new one after 2 s unseen). Reference: <c>seenCount</c>.</summary>
    public int SeenCount { get; private set; }
    public bool Moving { get; private set; }
    public ThingState State { get; private set; } = ThingState.Roam;
    /// <summary>When it means to reach the robot: set <see cref="StrikeLead"/> s ahead once it commits to an attack
    /// (late if the robot comes within arm's reach first); null when it is not going to attack.</summary>
    public double? StrikeAt { get; private set; }
    /// <summary>Stalking this long makes it attack [s] (drawn anew after each attack).</summary>
    public double AttackAfter { get; set; }
    /// <summary>Where it is heading (hunt: the noise or light; stalk: the hiding or peeking spot).</summary>
    public Vec2? Goal => _goal;
    /// <summary>Stalk: true while it stands where it can see the robot.</summary>
    public bool Peeking => State == ThingState.Stalk && _peeking;

    /// <summary>A sensor return from <paramref name="p"/> at <paramref name="time"/>: if it is on the Thing, the Thing is
    /// watched. Reference: <c>Sim.thingSeen</c>.</summary>
    public void Seen(Vec3 p, double time)
    {
        if (MathUtil.Hypot(Position.X - p.X, Position.Y - p.Y) >= 0.5) return;
        if (time - SeenTime > 2) SeenCount++;
        SeenTime = time;
    }

    private bool Calm(double time) => time < _cooldownUntil || State is ThingState.Stunned or ThingState.Fleeing or ThingState.Dead;

    public bool Dead => State == ThingState.Dead;
    /// <summary>Height of what is left after a shot [m].</summary>
    public const double HeapHeight = 0.35;

    /// <summary>The robot landed a hop at <paramref name="at"/>: heard within <see cref="HearRange"/> (half through walls).</summary>
    /// <param name="range">How far this noise carries (a shot: much further than a hop).</param>
    public void Hear(Vec3 at, double time, double range = HearRange)
    {
        if (Calm(time) || State is ThingState.Stalk or ThingState.Attack) return;
        double d = Flat(at);
        if (d > range || (d > range / 2 && !LineOfSight(at))) return;
        StartHunt(at, time);
    }

    /// <summary>A shot hit it: it goes down and stays down (what is left is a low heap the sensors still see).</summary>
    public void Kill()
    {
        if (Dead) return;
        State = ThingState.Dead;
        StrikeAt = null;
        _goal = null;
        Moving = false;
        Vec3 p = Position;
        _terrain.MovePrim(_prim, new Vec3(p.X, p.Y, HeapHeight - Height / 2));
    }

    /// <summary>Light at <paramref name="at"/> (LED still, laser line, strobe): seen within <paramref name="range"/> in line of sight.</summary>
    public void Light(Vec3 at, double range, double time)
    {
        if (Calm(time) || State is ThingState.Stalk or ThingState.Attack) return;
        if (Flat(at) > range || !LineOfSight(at)) return;
        StartHunt(at, time);
    }

    private void StartHunt(Vec3 at, double time)
    {
        State = ThingState.Hunt;
        _goal = new Vec2(at.X, at.Y);
        _phaseUntil = time + 25; // gives up after a while
    }

    private double Flat(Vec3 p) => MathUtil.Hypot(p.X - Position.X, p.Y - Position.Y);

    /// <summary>Clear line between the Thing's head (or <paramref name="from"/>) and <paramref name="p"/>.</summary>
    private bool LineOfSight(Vec3 p, Vec2? from = null)
    {
        Vec2 f = from ?? new Vec2(Position.X, Position.Y);
        Vec3 target = p with { Z = p.Z + 0.05 };
        Vec3 head = new(f.X, f.Y, 1.0);
        Vec3 d = target - head;
        double len = d.Length;
        if (len < 1e-6) return true;
        Vec3 u = d * (1 / len);
        Vec3 start = head + u * (Radius + 0.05); // out of its own body
        double rest = len - Radius - 0.05;
        if (rest <= 0) return true;
        return _terrain.RayAll(start, u, rest - 0.05, null) is not { } hit || hit.Material == Materials.Unknown;
    }

    /// <summary>The strobe went off at <paramref name="from"/>: if the Thing is within <paramref name="range"/> and in
    /// line of sight, it freezes and then flees. True if it was hit.</summary>
    public bool Flash(Vec3 from, double range, double time)
    {
        if (Dead || Flat(from) > range || !LineOfSight(from)) return false;
        _stunUntil = time + StunTime;
        _fleeUntil = _stunUntil + FleeTime;
        _cooldownUntil = _fleeUntil + StrobeCooldown * Params.Cooldown;
        _goal = null;
        return true;
    }

    /// <summary>One update (every 50 ms) against the robot <paramref name="r"/>.</summary>
    public void Update(double dt, double time, IRobot r)
    {
        Moving = false;
        if (Dead) return;
        bool watched = time - SeenTime < WatchHold;
        if (time < _stunUntil) { State = ThingState.Stunned; StrikeAt = null; return; }
        if (time < _fleeUntil)
        {
            State = ThingState.Fleeing;
            StrikeAt = null;
            Walk(dt, FleeSpeed, new Vec2(r.Position.X, r.Position.Y), away: true, time);
            return;
        }
        if (State is ThingState.Stunned or ThingState.Fleeing) { State = ThingState.Roam; _goal = null; }

        double d = Flat(r.Position);
        bool sees = d < SightRange && LineOfSight(r.Position);
        if (sees)
        {
            _lastSightTime = time;
            _lastSeenRobot = new Vec2(r.Position.X, r.Position.Y);
        }
        bool calm = time < _cooldownUntil;

        switch (State)
        {
            case ThingState.Roam:
            case ThingState.Hunt:
                if (sees && !calm && !r.Fallen) { StartStalk(time); break; }
                if (State == ThingState.Hunt && (time > _phaseUntil || (_goal is Vec2 hg && Flat(new Vec3(hg.X, hg.Y, 0)) < 0.5)))
                {
                    // nothing here: wait a moment, then wander again
                    State = ThingState.Roam;
                    _goal = null;
                    _phaseUntil = time + 3;
                }
                if (State == ThingState.Roam)
                {
                    if (time < _phaseUntil) return;
                    if (_goal is not Vec2 g || Flat(new Vec3(g.X, g.Y, 0)) < 0.6) _goal = RandomRoom();
                }
                Walk(dt, State == ThingState.Hunt ? HuntSpeed : RoamSpeed, _goal!.Value, away: false, time);
                break;

            case ThingState.Stalk:
                if (calm || r.Fallen) { State = ThingState.Roam; _goal = null; break; }
                if (time - _lastSightTime > 10)
                {
                    // lost it: look where it was last
                    StartHunt(new Vec3(_lastSeenRobot.X, _lastSeenRobot.Y, 0), time);
                    break;
                }
                // once its patience (AttackAfter of stalking) runs out it commits: the hit is planned StrikeLead s
                // ahead, and it keeps stalking until it must set off to arrive then. Only a robot that blunders into
                // arm's reach brings the hit forward.
                if (StrikeAt is null && time - _stalkSince >= AttackAfter) StrikeAt = time + StrikeLead;
                if (d < CorneredDistance) StrikeAt = Math.Min(StrikeAt ?? double.MaxValue, time + d / (AttackSpeed * Params.Speed));
                if (StrikeAt is double at && time >= at - d / (AttackSpeed * Params.Speed)) { State = ThingState.Attack; _goal = null; break; }
                Stalk(dt, time, r, sees, watched, d);
                break;

            case ThingState.Attack:
                if (calm) { State = ThingState.Roam; break; }
                if (d > 9) { StartHunt(r.Position, time); break; }
                if (d < ReachDistance && !r.Fallen) { Hit(time, r, d); break; }
                Walk(dt, watched ? WatchedAttackSpeed : AttackSpeed, new Vec2(r.Position.X, r.Position.Y), away: false, time);
                break;
        }
        if (State is not (ThingState.Stalk or ThingState.Attack)) StrikeAt = null;
    }

    private void StartStalk(double time)
    {
        State = ThingState.Stalk;
        _stalkSince = time;
        _peeking = true; // it has just seen the robot: hide first
        _phaseUntil = time;
        _goal = null;
    }

    /// <summary>Hide behind something, wait, step out where it can see the robot, look, hide again; caught by a
    /// sensor it ducks back at once.</summary>
    private void Stalk(double dt, double time, IRobot r, bool sees, bool watched, double d)
    {
        var robot = new Vec2(r.Position.X, r.Position.Y);
        bool phaseOver = time >= _phaseUntil && (_goal is not Vec2 g0 || Flat(new Vec3(g0.X, g0.Y, 0)) < 0.35);
        if (_peeking && (watched || phaseOver))
        {
            _peeking = false;
            _goal = Spot(r.Position, wantSight: false);
            _phaseUntil = time + 3 + 3 * _rng.NextDouble();
        }
        else if (!_peeking && phaseOver)
        {
            _peeking = true;
            _goal = Spot(r.Position, wantSight: true);
            _phaseUntil = time + 1.5 + 1.5 * _rng.NextDouble();
        }
        if (_goal is Vec2 g && Flat(new Vec3(g.X, g.Y, 0)) > 0.3) Walk(dt, StalkSpeed, g, away: false, time);
        else if (d < StalkNear) Walk(dt, StalkSpeed, robot, away: true, time); // too close: back off
    }

    /// <summary>The nearest open spot <see cref="StalkNear"/>..<see cref="StalkFar"/> m from the robot that sees it
    /// (<paramref name="wantSight"/>) or is hidden from it; null if none.</summary>
    private Vec2? Spot(Vec3 robot, bool wantSight)
    {
        Vec2? best = null;
        double bd = double.MaxValue;
        for (double rr = StalkNear + 0.3; rr <= StalkFar; rr += 0.55)
            for (int k = 0; k < 20; k++)
            {
                double a = k * Math.Tau / 20;
                var p = new Vec2(robot.X + Math.Cos(a) * rr, robot.Y + Math.Sin(a) * rr);
                if (!OpenAt(p)) continue;
                double dist = MathUtil.Hypot(p.X - Position.X, p.Y - Position.Y);
                if (dist >= bd || LineOfSight(robot, p) != wantSight) continue;
                bd = dist;
                best = p;
            }
        return best;
    }

    private bool OpenAt(Vec2 p)
    {
        int n = _level.OpenN;
        double g = _level.OpenCell, o = _terrain.Origin;
        int i = (int)Math.Floor((p.X - o) / g), j = (int)Math.Floor((p.Y - o) / g);
        return i >= 0 && j >= 0 && i < n && j < n && _level.Open[j * n + i];
    }

    private Vec2 RandomRoom()
    {
        var big = new List<Room>();
        foreach (Room rm in _level.Rooms) if (rm.Big && Flat(new Vec3(rm.Center.X, rm.Center.Y, 0)) > 3) big.Add(rm);
        if (big.Count == 0) big.AddRange(_level.Rooms);
        return big[(int)Math.Floor(_rng.NextDouble() * big.Count)].Center;
    }

    private void Hit(double time, IRobot r, double d)
    {
        double tx = r.Position.X - Position.X, ty = r.Position.Y - Position.Y;
        r.Kick(new Vec3(-tx / d * 1.5, -ty / d * 1.5, 1.2), new Vec3(8 * (_rng.NextDouble() - 0.5), 8 * (_rng.NextDouble() - 0.5), 6));
        if (r.Radio is { } radio) radio.JamUntil = time + JamTime;
        Attacks++;
        AttackAfter = (25 + 20 * _rng.NextDouble()) * Params.Cooldown;
        _fleeUntil = time + HitFleeTime;
        _cooldownUntil = _fleeUntil + HitCooldown * Params.Cooldown;
        State = ThingState.Fleeing;
        _goal = null;
    }

    /// <summary>Breadth-first distances (in cells) from <paramref name="target"/> over the open cells; null if the
    /// target is not in open space.</summary>
    private int[]? Flow(Vec2 target)
    {
        int n = _level.OpenN;
        double g = _level.OpenCell, o = _terrain.Origin;
        var dist = new int[n * n];
        Array.Fill(dist, -1);
        int ti = (int)Math.Floor((target.X - o) / g), tj = (int)Math.Floor((target.Y - o) / g);
        if (ti < 0 || tj < 0 || ti >= n || tj >= n) return null;
        int rk = tj * n + ti;
        if (!_level.Open[rk]) return null;
        var q = new Queue<int>();
        dist[rk] = 0;
        q.Enqueue(rk);
        ReadOnlySpan<(int A, int B)> nb = stackalloc (int, int)[] { (1, 0), (-1, 0), (0, 1), (0, -1) };
        while (q.Count > 0)
        {
            int k = q.Dequeue(), i = k % n, j = k / n;
            foreach (var (a, b) in nb)
            {
                int ii = i + a, jj = j + b, kk = jj * n + ii;
                if (ii < 0 || jj < 0 || ii >= n || jj >= n || !_level.Open[kk] || dist[kk] >= 0) continue;
                dist[kk] = dist[k] + 1;
                q.Enqueue(kk);
            }
        }
        return dist;
    }

    /// <summary>One step along the flow field: downhill towards <paramref name="goal"/>, or uphill away from it.</summary>
    private void Walk(double dt, double speed, Vec2 goal, bool away, double time)
    {
        speed *= Params.Speed;
        Vec3 p = Position;
        double tx = goal.X - p.X, ty = goal.Y - p.Y, d = MathUtil.Hypot(tx, ty);
        Vec2 dir = d > 1e-6 ? new Vec2(tx / d, ty / d) : new Vec2(0, 0);
        if (away) dir = new Vec2(-dir.X, -dir.Y);
        if (_field is null || time - _fieldTime > 1 || (goal - _fieldGoal).Length > 0.25)
        {
            _field = Flow(goal);
            _fieldTime = time;
            _fieldGoal = goal;
        }
        if (_field is { } f)
        {
            int n = _level.OpenN;
            double g = _level.OpenCell, o = _terrain.Origin;
            int i = (int)Math.Floor((p.X - o) / g), j = (int)Math.Floor((p.Y - o) / g);
            int here = i >= 0 && j >= 0 && i < n && j < n ? f[j * n + i] : -1;
            double bd = here >= 0 ? here : (away ? -1 : 1e9);
            (int A, int B)? best = null;
            for (int b = -1; b <= 1; b++)
                for (int a = -1; a <= 1; a++)
                {
                    int ii = i + a, jj = j + b;
                    if (ii < 0 || jj < 0 || ii >= n || jj >= n) continue;
                    int v = f[jj * n + ii];
                    if (v >= 0 && (away ? v > bd : v < bd))
                    {
                        bd = v;
                        best = (a, b);
                    }
                }
            if (best is var (ba, bb))
            {
                double l = MathUtil.Hypot(ba, bb);
                dir = new Vec2(ba / l, bb / l);
            }
            else if (away) dir = new Vec2(0, 0); // cornered: a dead end, stays put
            else if (here == 0) dir = d > 1e-6 ? dir : new Vec2(0, 0); // in the goal's cell: straight to it
        }
        double step = Math.Min(speed * dt, away ? speed * dt : d);
        if (step <= 0) return;
        _terrain.MovePrim(_prim, new Vec3(p.X + dir.X * step, p.Y + dir.Y * step, Height / 2));
        Moving = true;
    }
}
