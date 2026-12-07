using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

/// <summary>A loose object: an upright crate that slides and turns on the floor, or a stone that rolls.</summary>
public enum PropShape { Crate, Stone }

/// <summary>One loose object (new, not in the reference). Its state is the truth; robots only feel or measure it.</summary>
public sealed class LooseObject
{
    public PropShape Shape { get; init; }
    /// <summary>Crate: half size along its own x, y, z [m].</summary>
    public Vec3 HalfExtents { get; init; }
    /// <summary>Stone: radius [m].</summary>
    public double Radius { get; init; }
    public double Mass { get; init; }
    public int Material { get; init; }
    public string Kind { get; init; } = "";
    /// <summary>Centre [m].</summary>
    public Vec3 Position { get; internal set; }
    public Vec3 Velocity { get; internal set; }
    /// <summary>Crate: turned about z only. Stone: any attitude (it rolls).</summary>
    public Quat Attitude { get; internal set; } = Quat.Identity;
    /// <summary>World frame [rad/s].</summary>
    public Vec3 AngularVelocity { get; internal set; }
    internal Vec3 Force, Torque;

    /// <summary>Highest point [m].</summary>
    public double Top => Shape == PropShape.Crate ? Position.Z + HalfExtents.Z : Position.Z + Radius;
}

/// <summary>What a walker needs to stand on loose objects and bump into them.</summary>
public interface IPropSupport
{
    /// <summary>The ground without the loose objects.</summary>
    ITerrain Ground { get; }
    /// <summary>The object whose surface <paramref name="p"/> rests on (within <paramref name="tol"/>), or -1.</summary>
    int PropAt(Vec3 p, double tol);
    Vec3 ToLocal(int id, Vec3 p);
    Vec3 ToWorld(int id, Vec3 local);
    /// <summary>Outward surface normal at <paramref name="p"/> on object <paramref name="id"/>.</summary>
    Vec3 NormalAt(int id, Vec3 p);
    Vec3 PointVelocity(int id, Vec3 p);
    /// <summary>The object <paramref name="p"/> is inside, how deep and which way out; -1 if none.</summary>
    int Penetration(Vec3 p, out double depth, out Vec3 normal);
    /// <summary>Pushes object <paramref name="id"/> at <paramref name="point"/> with <paramref name="force"/> for this tick.</summary>
    void Push(int id, Vec3 point, Vec3 force);
}

/// <summary>
/// The level with loose objects on it (new, not in the reference). Crates stay upright and slide and turn on the floor
/// with Coulomb friction; stones roll without slipping (a push off their centre, or a slope, sets them rolling, a
/// little rolling resistance stops them). Both rest on the ground under them, fall into holes and are stopped by
/// walls. Objects do not hit each other yet. As an <see cref="ITerrain"/> the objects are part of the surface (feet
/// can stand on them, rays hit them); as an <see cref="IPropSupport"/> a walker can push them. Call
/// <see cref="Step"/> once per physics tick after the robots have pushed.
/// </summary>
public sealed class PropWorld : ITerrain, IPropSupport
{
    private const double G = 9.81, CrateFriction = 0.5, RollResistance = 0.03;
    private readonly ITerrain _ground;

    public PropWorld(ITerrain ground) => _ground = ground;

    public ITerrain Ground => _ground;
    public List<LooseObject> Props { get; } = new();

    public int AddCrate(Vec2 at, Vec3 size, double mass, double yaw = 0, int material = Levels.Materials.Wood, string kind = "crate")
    {
        var p = new LooseObject
        {
            Shape = PropShape.Crate, HalfExtents = size * 0.5, Mass = mass, Material = material, Kind = kind,
            Attitude = Quat.FromAxisAngle(Vec3.UnitZ, yaw),
        };
        p.Position = new Vec3(at.X, at.Y, CrateFloor(p, at) + p.HalfExtents.Z);
        Props.Add(p);
        return Props.Count - 1;
    }

    public int AddStone(Vec2 at, double radius, double mass, int material = Levels.Materials.DarkRock, string kind = "stone")
    {
        var p = new LooseObject { Shape = PropShape.Stone, Radius = radius, Mass = mass, Material = material, Kind = kind };
        p.Position = new Vec3(at.X, at.Y, _ground.TopAt(at.X, at.Y) + radius);
        Props.Add(p);
        return Props.Count - 1;
    }

    // ---------------------------------------------------------------- dynamics

    public void Step(double dt)
    {
        foreach (LooseObject p in Props)
        {
            if (p.Shape == PropShape.Crate) StepCrate(p, dt);
            else StepStone(p, dt);
            p.Force = p.Torque = Vec3.Zero;
        }
    }

    private double CrateFloor(LooseObject p, Vec2 at)
    {
        Mat3 r = Mat3.FromQuat(p.Attitude);
        double z = _ground.TopAt(at.X, at.Y);
        for (int c = 0; c < 4; c++)
        {
            Vec3 o = r * new Vec3((c & 1) == 0 ? p.HalfExtents.X : -p.HalfExtents.X, (c & 2) == 0 ? p.HalfExtents.Y : -p.HalfExtents.Y, 0);
            z = Math.Max(z, _ground.TopAt(at.X + o.X * 0.9, at.Y + o.Y * 0.9));
        }
        return z;
    }

    private void StepCrate(LooseObject p, double dt)
    {
        Vec3 h = p.HalfExtents;
        double floor = CrateFloor(p, new Vec2(p.Position.X, p.Position.Y)), rest = floor + h.Z;
        // falling (pushed over an edge or into a pit)
        if (p.Position.Z > rest + 1e-3 || p.Velocity.Z > 0)
        {
            Vec3 v = p.Velocity + new Vec3(p.Force.X / p.Mass, p.Force.Y / p.Mass, p.Force.Z / p.Mass - G) * dt;
            Vec3 pos = p.Position + v * dt;
            if (pos.Z <= rest) { pos = new Vec3(pos.X, pos.Y, rest); v = new Vec3(v.X, v.Y, 0); }
            p.Velocity = v;
            p.Position = pos;
        }
        else
        {
            p.Position = new Vec3(p.Position.X, p.Position.Y, rest);
            double n = Math.Max(0, p.Mass * G - p.Force.Z), lim = CrateFriction * n;
            var vh = new Vec2(p.Velocity.X, p.Velocity.Y);
            var fh = new Vec2(p.Force.X, p.Force.Y);
            if (vh.Length < 1e-4 && fh.Length <= lim) vh = new Vec2(0, 0); // static friction holds it
            else
            {
                Vec2 dir = vh.Length > 1e-4 ? vh * (1 / vh.Length) : fh * (1 / fh.Length);
                Vec2 nv = vh + (fh - dir * lim) * (dt / p.Mass);
                vh = nv.X * dir.X + nv.Y * dir.Y < 0 && fh.Length <= lim ? new Vec2(0, 0) : nv; // friction stops, never reverses
            }
            double iz = p.Mass * (4 * h.X * h.X + 4 * h.Y * h.Y) / 12, tlim = lim * (h.X + h.Y) / 3, w = p.AngularVelocity.Z;
            if (Math.Abs(w) < 1e-3 && Math.Abs(p.Torque.Z) <= tlim) w = 0;
            else
            {
                double sw = Math.Abs(w) > 1e-3 ? Math.Sign(w) : Math.Sign(p.Torque.Z);
                double nw = w + (p.Torque.Z - sw * tlim) * dt / iz;
                w = nw * sw < 0 && Math.Abs(p.Torque.Z) <= tlim ? 0 : nw;
            }
            p.Velocity = new Vec3(vh.X, vh.Y, 0);
            p.AngularVelocity = new Vec3(0, 0, w);
            p.Position += p.Velocity * dt;
            p.Attitude = (Quat.FromAxisAngle(Vec3.UnitZ, w * dt) * p.Attitude).Normalized();
        }
        // walls: the corners at half height are pushed back out
        Mat3 r = Mat3.FromQuat(p.Attitude);
        for (int c = 0; c < 4; c++)
        {
            Vec3 o = r * new Vec3((c & 1) == 0 ? h.X : -h.X, (c & 2) == 0 ? h.Y : -h.Y, 0);
            WallOut(p, p.Position + o);
        }
    }

    private void StepStone(LooseObject p, double dt)
    {
        double rad = p.Radius, rest = _ground.TopAt(p.Position.X, p.Position.Y) + rad;
        if (p.Position.Z > rest + 1e-3 || p.Velocity.Z > 0)
        {
            Vec3 v = p.Velocity + new Vec3(p.Force.X / p.Mass, p.Force.Y / p.Mass, p.Force.Z / p.Mass - G) * dt;
            Vec3 pos = p.Position + v * dt;
            if (pos.Z <= rest) { pos = new Vec3(pos.X, pos.Y, rest); v = new Vec3(v.X, v.Y, 0); }
            p.Velocity = v;
            p.Position = pos;
            p.Attitude = p.Attitude.Integrate(Mat3.FromQuat(p.Attitude).TransposeMultiply(p.AngularVelocity), dt).Normalized();
        }
        else
        {
            // rolling without slipping about the contact point C below the centre (on the ground's normal)
            Vec3 n = _ground.Normal(p.Position.X, p.Position.Y), arm = n * rad;
            Vec3 weight = new(0, 0, -p.Mass * G);
            Vec3 tauC = p.Torque + Vec3.Cross(arm, p.Force) + Vec3.Cross(arm, weight); // p.Torque is about the centre
            tauC -= n * Vec3.Dot(tauC, n); // spinning about the normal is not modelled
            double load = Math.Max(0, -Vec3.Dot(p.Force + weight, n)), ic = 1.4 * p.Mass * rad * rad;
            double tlim = RollResistance * load * rad;
            Vec3 w = p.AngularVelocity - n * Vec3.Dot(p.AngularVelocity, n);
            if (w.Length < 1e-3 && tauC.Length <= tlim) w = Vec3.Zero;
            else
            {
                Vec3 dir = w.Length > 1e-3 ? w * (1 / w.Length) : tauC * (1 / tauC.Length);
                Vec3 nw = w + (tauC - dir * tlim) * (dt / ic);
                w = Vec3.Dot(nw, dir) < 0 && tauC.Length <= tlim ? Vec3.Zero : nw;
            }
            Vec3 v = Vec3.Cross(w, arm);
            p.AngularVelocity = w;
            p.Velocity = v;
            p.Position += v * dt;
            double z = _ground.TopAt(p.Position.X, p.Position.Y) + rad;
            if (z >= p.Position.Z - 1e-3) p.Position = new Vec3(p.Position.X, p.Position.Y, z); // else it falls next tick
            p.Attitude = p.Attitude.Integrate(Mat3.FromQuat(p.Attitude).TransposeMultiply(w), dt).Normalized();
        }
        for (int k = 0; k < 8; k++)
        {
            double a = k * Math.PI / 4;
            WallOut(p, p.Position + new Vec3(Math.Cos(a), Math.Sin(a), 0) * rad);
        }
    }

    /// <summary>Pushes the object out of a wall (a point of its outline inside something solid) and stops it going in.</summary>
    private void WallOut(LooseObject p, Vec3 at)
    {
        if (_ground.Contact(at) is not { } c || c.Depth <= 0) return;
        var nh = new Vec3(c.Normal.X, c.Normal.Y, 0);
        double l = nh.Length;
        if (l < 0.3) return; // floor, not a wall
        nh *= 1 / l;
        p.Position += nh * Math.Min(c.Depth, 0.02);
        double vn = Vec3.Dot(p.Velocity, nh);
        if (vn < 0)
        {
            p.Velocity -= nh * (1.3 * vn);
            if (p.Shape == PropShape.Stone)
            {
                Vec3 n = _ground.Normal(p.Position.X, p.Position.Y);
                p.AngularVelocity = Vec3.Cross(n, p.Velocity) * (1 / p.Radius);
            }
        }
    }

    // ---------------------------------------------------------------- pushing and standing on

    public void Push(int id, Vec3 point, Vec3 force)
    {
        LooseObject p = Props[id];
        p.Force += force;
        p.Torque += Vec3.Cross(point - p.Position, force);
    }

    public int PropAt(Vec3 q, double tol)
    {
        int best = -1;
        double bd = tol;
        for (int i = 0; i < Props.Count; i++)
        {
            LooseObject p = Props[i];
            double d;
            if (p.Shape == PropShape.Crate)
            {
                Vec3 l = ToLocal(i, q), h = p.HalfExtents;
                if (Math.Abs(l.X) > h.X + tol || Math.Abs(l.Y) > h.Y + tol) continue;
                d = Math.Abs(l.Z - h.Z);
            }
            else
            {
                Vec3 r = q - p.Position;
                if (r.Z < 0.2 * p.Radius) continue; // below its equator: not standing on it
                d = Math.Abs(r.Length - p.Radius);
            }
            if (d <= bd) { bd = d; best = i; }
        }
        return best;
    }

    public Vec3 ToLocal(int id, Vec3 q) => Mat3.FromQuat(Props[id].Attitude).TransposeMultiply(q - Props[id].Position);

    public Vec3 ToWorld(int id, Vec3 local) => Props[id].Position + Mat3.FromQuat(Props[id].Attitude) * local;

    public Vec3 NormalAt(int id, Vec3 q)
    {
        LooseObject p = Props[id];
        if (p.Shape == PropShape.Stone) return (q - p.Position).Normalized();
        Vec3 l = ToLocal(id, q), h = p.HalfExtents;
        // the face it is nearest to
        double dx = h.X - Math.Abs(l.X), dy = h.Y - Math.Abs(l.Y), dz = h.Z - Math.Abs(l.Z);
        Vec3 nl = dz <= dx && dz <= dy ? new Vec3(0, 0, Math.Sign(l.Z)) : dx <= dy ? new Vec3(Math.Sign(l.X), 0, 0) : new Vec3(0, Math.Sign(l.Y), 0);
        return Mat3.FromQuat(p.Attitude) * nl;
    }

    public Vec3 PointVelocity(int id, Vec3 q) => Props[id].Velocity + Vec3.Cross(Props[id].AngularVelocity, q - Props[id].Position);

    public int Penetration(Vec3 q, out double depth, out Vec3 normal)
    {
        int best = -1;
        depth = 0;
        normal = Vec3.UnitZ;
        for (int i = 0; i < Props.Count; i++)
        {
            LooseObject p = Props[i];
            double d;
            if (p.Shape == PropShape.Stone)
            {
                Vec3 r = q - p.Position;
                d = p.Radius - r.Length;
                if (d > depth) { depth = d; best = i; normal = r.Normalized(); }
                continue;
            }
            Vec3 l = ToLocal(i, q), h = p.HalfExtents;
            double dx = h.X - Math.Abs(l.X), dy = h.Y - Math.Abs(l.Y), dz = h.Z - Math.Abs(l.Z);
            if (dx <= 0 || dy <= 0 || dz <= 0) continue;
            d = Math.Min(dx, Math.Min(dy, dz));
            if (d > depth) { depth = d; best = i; normal = NormalAt(i, q); }
        }
        return best;
    }

    // ---------------------------------------------------------------- ITerrain: the ground plus the objects

    public double Height(double x, double y) => _ground.Height(x, y);
    public Vec3 Normal(double x, double y) => _ground.Normal(x, y);

    public int MaterialAt(double x, double y)
    {
        int id = TopProp(x, y, out _);
        return id >= 0 ? Props[id].Material : _ground.MaterialAt(x, y);
    }

    public double TopAt(double x, double y)
    {
        double g = _ground.TopAt(x, y);
        return TopProp(x, y, out double z) >= 0 ? Math.Max(g, z) : g;
    }

    /// <summary>The object with the highest surface straight over (x, y), and that height.</summary>
    private int TopProp(double x, double y, out double top)
    {
        int best = -1;
        top = double.MinValue;
        for (int i = 0; i < Props.Count; i++)
        {
            LooseObject p = Props[i];
            double z;
            if (p.Shape == PropShape.Crate)
            {
                Vec3 l = ToLocal(i, new Vec3(x, y, p.Position.Z));
                if (Math.Abs(l.X) > p.HalfExtents.X || Math.Abs(l.Y) > p.HalfExtents.Y) continue;
                z = p.Top;
            }
            else
            {
                double dx = x - p.Position.X, dy = y - p.Position.Y, r2 = p.Radius * p.Radius - dx * dx - dy * dy;
                if (r2 <= 0) continue;
                z = p.Position.Z + Math.Sqrt(r2);
            }
            if (z > top) { top = z; best = i; }
        }
        return best;
    }

    public Contact? Contact(Vec3 q)
    {
        Contact? g = _ground.Contact(q);
        if (Penetration(q, out double d, out Vec3 n) >= 0 && (g is null || d > g.Value.Depth)) return new Contact(d, n);
        return g;
    }

    public bool SolidAt(Vec3 q) => _ground.SolidAt(q) || Penetration(q, out _, out _) >= 0;

    public RayHit? RayAll(Vec3 o, Vec3 d, double tMax, Rng? rng)
    {
        RayHit? best = _ground.RayAll(o, d, tMax, rng);
        double tBest = best?.T ?? tMax;
        for (int i = 0; i < Props.Count; i++)
        {
            LooseObject p = Props[i];
            if (p.Shape == PropShape.Stone)
            {
                Vec3 oc = o - p.Position;
                double b = Vec3.Dot(oc, d), c = Vec3.Dot(oc, oc) - p.Radius * p.Radius, disc = b * b - c;
                if (disc < 0) continue;
                double t = -b - Math.Sqrt(disc);
                if (t > 1e-6 && t < tBest) { tBest = t; best = new RayHit(t, (o + d * t - p.Position).Normalized(), p.Material, false); }
                continue;
            }
            // box: slabs in its own frame
            Vec3 lo = ToLocal(i, o), ld = Mat3.FromQuat(p.Attitude).TransposeMultiply(d), h = p.HalfExtents;
            double t0 = double.MinValue, t1 = double.MaxValue;
            int axis = -1;
            bool miss = false;
            for (int a = 0; a < 3; a++)
            {
                double oa = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z, da = a == 0 ? ld.X : a == 1 ? ld.Y : ld.Z;
                double ha = a == 0 ? h.X : a == 1 ? h.Y : h.Z;
                if (Math.Abs(da) < 1e-12) { if (Math.Abs(oa) > ha) { miss = true; break; } continue; }
                double ta = (-ha - oa) / da, tb = (ha - oa) / da;
                if (ta > tb) (ta, tb) = (tb, ta);
                if (ta > t0) { t0 = ta; axis = a; }
                t1 = Math.Min(t1, tb);
            }
            if (miss || t0 > t1 || t0 <= 1e-6 || t0 >= tBest || axis < 0) continue;
            double s = -Math.Sign(axis == 0 ? ld.X : axis == 1 ? ld.Y : ld.Z);
            Vec3 nl = axis == 0 ? new Vec3(s, 0, 0) : axis == 1 ? new Vec3(0, s, 0) : new Vec3(0, 0, s);
            tBest = t0;
            best = new RayHit(t0, Mat3.FromQuat(p.Attitude) * nl, p.Material, false);
        }
        return best;
    }
}
