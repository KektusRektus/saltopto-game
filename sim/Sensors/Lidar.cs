using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Sim.Sensors;

/// <summary>
/// A two-axis rotating lidar of the kind sold for small legged robots (numbers close to a 4D lidar such as Unitree's
/// L1, range cut to 10 m): a 905 nm beam measures 21 600 points a second; a mirror spins it 180 times a second in a
/// plane tilted 30° off vertical, and the head turns 11 times a second about the vertical. The window lets it see
/// ±45° about the horizon. Range noise 2 cm; 10 m at 90 % reflectivity, less on dark surfaces.
/// Settings (the operator's, per module): on or off, and how many points a second the ESP32 forwards.
/// </summary>
public sealed record LidarParams
{
    public bool On { get; init; } = true;
    /// <summary>Range at 90 % reflectivity [m] (shorter on darker surfaces, as the square root).</summary>
    public double Range { get; init; } = 10.0;
    public double MinRange { get; init; } = 0.05;
    /// <summary>Points the lidar measures a second.</summary>
    public double PointRate { get; init; } = 21600;
    /// <summary>Points a second the ESP32 forwards over the radio (it thins the rest).</summary>
    public double SendRate { get; init; } = 2000;
    /// <summary>Head turns a second about the body's vertical, mirror turns a second [1/s].</summary>
    public double HeadRate { get; init; } = 11;
    public double FastRate { get; init; } = 180;
    /// <summary>Fast axis tilt up from horizontal [rad]: the scan plane leans this far off vertical.</summary>
    public double Tilt { get; init; } = 30 * MathUtil.Deg;
    /// <summary>The window: elevations it sees, about the body's horizontal [rad].</summary>
    public double FovUp { get; init; } = 45 * MathUtil.Deg;
    public double FovDown { get; init; } = -45 * MathUtil.Deg;
    public double RangeNoise { get; init; } = 0.02;
    /// <summary>Electrical power while on [W].</summary>
    public double Power { get; init; } = 4.5;
    /// <summary>Points are sent in windows this long [s].</summary>
    public double PacketPeriod { get; init; } = 0.05;
    /// <summary>Optical centre in the body frame [m]: on top of the walker's nose.</summary>
    public Vec3 Position { get; init; } = new(0.12, 0, 0.07);
}

/// <summary>The lidar module. It only casts the points the ESP32 forwards (the rest would be thinned anyway).</summary>
public sealed class Lidar
{
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly List<double> _time = new();
    private readonly List<float> _head = new(), _fast = new(), _range = new();
    private double _next, _windowStart;

    public Lidar(LidarParams p, ITerrain terrain, Rng rng)
    {
        Params = p;
        _terrain = terrain;
        _rng = rng;
    }

    public LidarParams Params { get; set; }
    public int Packets { get; private set; }
    public long Points { get; private set; }
    /// <summary>Called with the world point of a return from a creature.</summary>
    public Action<Vec3>? CreatureHit { get; set; }

    /// <summary>Measures the points due up to <paramref name="time"/> from the true pose; true when a window is
    /// complete and its points wait in <see cref="TakeWindow"/>.</summary>
    public bool Tick(double time, Vec3 position, Quat attitude)
    {
        LidarParams p = Params;
        if (!p.On) { _next = time; _windowStart = time; Clear(); return false; }
        double dt = 1 / Math.Max(1, Math.Min(p.SendRate, p.PointRate));
        Mat3 r = Mat3.FromQuat(attitude);
        Vec3 o = position + r * p.Position;
        if (_next < time - 0.1) _next = time; // was off or the clock jumped
        for (; _next < time; _next += dt)
        {
            // the ESP32 keeps one measured point per slot, any of them: the pattern does not repeat
            double ts = _next + _rng.NextDouble() * dt;
            double head = Wrap(2 * Math.PI * p.HeadRate * ts), fast = Wrap(2 * Math.PI * p.FastRate * ts);
            Vec3 db = LidarGeometry.Direction(head, fast, p.Tilt);
            double el = Math.Asin(Math.Clamp(db.Z, -1, 1));
            if (el > p.FovUp || el < p.FovDown) continue;
            if (db.X < 0 && db.Z < 0.15) continue; // over the walker's own back
            Vec3 d = r * db;
            if (_terrain.RayAll(o, d, p.Range, _rng) is not { } hit || hit.T < p.MinRange) continue;
            double refl = Materials.All[hit.Material].Reflectance;
            if (hit.T > p.Range * Math.Sqrt(Math.Clamp(refl / 0.9, 0.02, 1))) continue;
            if (hit.Material == Materials.Unknown) CreatureHit?.Invoke(o + d * hit.T);
            _time.Add(ts);
            _head.Add((float)head);
            _fast.Add((float)fast);
            _range.Add((float)(hit.T + _rng.NextGaussian() * p.RangeNoise));
        }
        if (time - _windowStart < p.PacketPeriod) return false;
        _windowStart = time;
        if (_range.Count == 0) return false;
        return true;
    }

    /// <summary>The finished window's points, ages counted back from <paramref name="time"/>; the window empties.</summary>
    public (float[] Age, float[] Head, float[] Fast, float[] Range) TakeWindow(double time)
    {
        var age = new float[_time.Count];
        for (int i = 0; i < age.Length; i++) age[i] = (float)(time - _time[i]);
        var w = (age, _head.ToArray(), _fast.ToArray(), _range.ToArray());
        Packets++;
        Points += age.Length;
        Clear();
        return w;
    }

    private void Clear()
    {
        _time.Clear(); _head.Clear(); _fast.Clear(); _range.Clear();
    }

    private static double Wrap(double a) => Math.IEEERemainder(a, 2 * Math.PI);
}
