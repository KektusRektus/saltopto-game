using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Creatures;

/// <summary>What the Thing is doing.</summary>
public enum ThingState { Stalking, Watched, Resting, Stunned, Fleeing }

/// <summary>
/// Whatever lives in the bunker. It only moves while no sensor is looking at it: it walks the bunker's open cells
/// towards the robot, and when it gets close it knocks the robot over and the radio goes dead for a while, then it is
/// somewhere else. Reference: <c>class Thing</c> in core.js (its own random stream here instead of the sim's).
/// The strobe (<see cref="Flash"/>) is not in the reference: it freezes the Thing for a moment and then drives it away.
/// </summary>
public sealed class Thing
{
    /// <summary>Walking speed [m/s]. Reference: <c>thingSpeed</c>.</summary>
    public const double Speed = 0.45;
    public const double Radius = 0.2, Height = 1.5;
    /// <summary>How long a glimpse keeps it still [s].</summary>
    public const double WatchHold = 0.6;
    public const double ReachDistance = 0.42;
    public const double RestAfterAttack = 12, JamTime = 3;
    /// <summary>Strobe: frozen this long, then fleeing this long at <see cref="FleeSpeedFactor"/> × speed [s].</summary>
    public const double StunTime = 1.5, FleeTime = 6, FleeSpeedFactor = 2.2;

    private readonly Terrain _terrain;
    private readonly BunkerLevel _level;
    private readonly Rng _rng;
    private readonly int _prim;
    private int[]? _field;
    private double _fieldTime = -9;
    private double _stunUntil = -9, _fleeUntil = -9;

    /// <param name="reuse">Index of a "thing" prim left in the terrain by an earlier world (a robot reset keeps the
    /// level): moved here instead of adding another; -1 = add one.</param>
    public Thing(BunkerLevel level, Vec2 position, Rng rng, int reuse = -1)
    {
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
    }

    public Vec3 Position => _terrain.Prims[_prim].Center;
    public double SeenTime { get; private set; } = -9;
    public double RestUntil { get; private set; }
    public int Attacks { get; private set; }
    /// <summary>Separate sightings (a new one after 2 s unseen). Reference: <c>seenCount</c>.</summary>
    public int SeenCount { get; private set; }
    public bool Moving { get; private set; }
    public ThingState State { get; private set; }

    /// <summary>A sensor return from <paramref name="p"/> at <paramref name="time"/>: if it is on the Thing, the Thing is
    /// watched. Reference: <c>Sim.thingSeen</c>.</summary>
    public void Seen(Vec3 p, double time)
    {
        if (MathUtil.Hypot(Position.X - p.X, Position.Y - p.Y) >= 0.5) return;
        if (time - SeenTime > 2) SeenCount++;
        SeenTime = time;
    }

    /// <summary>The strobe went off at <paramref name="from"/>: if the Thing is within <paramref name="range"/> and in
    /// line of sight, it freezes and then flees. True if it was hit.</summary>
    public bool Flash(Vec3 from, double range, double time)
    {
        Vec3 c = Position with { Z = from.Z };
        Vec3 to = c - from;
        double d = to.Length;
        if (d > range) return false;
        if (d > 1e-6 && _terrain.RayAll(from, to * (1 / d), d - Radius, null) is { } hit && hit.Material != Materials.Unknown) return false;
        _stunUntil = time + StunTime;
        _fleeUntil = _stunUntil + FleeTime;
        return true;
    }

    /// <summary>Breadth-first distances (in cells) from <paramref name="target"/> over the open cells; null if the
    /// target is not in open space.</summary>
    private int[]? Flow(Vec3 target)
    {
        int n = _level.OpenN;
        double g = _level.OpenCell, o = _terrain.Origin;
        var dist = new int[n * n];
        Array.Fill(dist, -1);
        int rk = (int)Math.Floor((target.Y - o) / g) * n + (int)Math.Floor((target.X - o) / g);
        if (rk < 0 || rk >= n * n || !_level.Open[rk]) return null;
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

    /// <summary>One update (every 50 ms) against the robot <paramref name="r"/>. Reference: <c>Thing.update</c>.</summary>
    public void Update(double dt, double time, Hopper r)
    {
        Moving = false;
        if (time < _stunUntil) { State = ThingState.Stunned; return; }
        if (time < _fleeUntil)
        {
            State = ThingState.Fleeing;
            Walk(dt * FleeSpeedFactor, r.Position, away: true, time);
            return;
        }
        if (time - SeenTime < WatchHold) { State = ThingState.Watched; return; }
        if (time < RestUntil) { State = ThingState.Resting; return; }
        State = ThingState.Stalking;
        Vec3 p = Position;
        double tx = r.Position.X - p.X, ty = r.Position.Y - p.Y, d = MathUtil.Hypot(tx, ty);
        if (d < ReachDistance && !r.Fallen)
        {
            r.Kick(new Vec3(-tx / d * 1.5, -ty / d * 1.5, 1.2), new Vec3(8 * (_rng.NextDouble() - 0.5), 8 * (_rng.NextDouble() - 0.5), 6));
            if (r.Radio is { } radio) radio.JamUntil = time + JamTime;
            Attacks++;
            RestUntil = time + RestAfterAttack;
            var far = new List<Room>();
            foreach (Room rm in _level.Rooms)
                if (rm.Big && MathUtil.Hypot(rm.Center.X - r.Position.X, rm.Center.Y - r.Position.Y) > 7) far.Add(rm);
            Vec2 to = far.Count > 0 ? far[(int)Math.Floor(_rng.NextDouble() * far.Count)].Center : new Vec2(p.X - tx / d * 6, p.Y - ty / d * 6);
            _terrain.MovePrim(_prim, new Vec3(to.X, to.Y, Height / 2));
            _field = null;
            return;
        }
        Walk(dt, r.Position, away: false, time);
    }

    /// <summary>One step along the flow field: downhill towards the robot, or uphill away from it.</summary>
    private void Walk(double dt, Vec3 robot, bool away, double time)
    {
        Vec3 p = Position;
        double tx = robot.X - p.X, ty = robot.Y - p.Y, d = MathUtil.Hypot(tx, ty);
        Vec2 dir = d > 1e-6 ? new Vec2(tx / d, ty / d) : new Vec2(0, 0);
        if (away) dir = new Vec2(-dir.X, -dir.Y);
        if (_field is null || time - _fieldTime > 1)
        {
            _field = Flow(robot);
            _fieldTime = time;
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
        }
        double step = Speed * dt;
        _terrain.MovePrim(_prim, new Vec3(p.X + dir.X * step, p.Y + dir.Y * step, Height / 2));
        Moving = true;
    }
}
