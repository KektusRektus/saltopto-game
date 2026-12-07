using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// A jerry-rigged shotgun on the walker's back: a short steel tube along the body's forward axis holding one .410
/// shell (five 000 buckshot pellets), fired by a servo-driven striker. No sights: the operator aims by turning the
/// walker (sitting up raises it). The pellets fan out about 3° from the axis; within <see cref="Range"/> a pellet that
/// hits the Thing kills it. The recoil shoves the 1.5 kg walker back hard enough to stagger it.
/// </summary>
public sealed record ShotgunParams
{
    public int Shells { get; init; } = 1;
    /// <summary>Muzzle in the body frame [m] (on the right of the back, clear of the lidar).</summary>
    public Vec3 Muzzle { get; init; } = new(0.13, -0.055, 0.055);
    /// <summary>Lethal range of a pellet [m].</summary>
    public double Range { get; init; } = 8;
    /// <summary>Half-angle of the pellet fan [rad].</summary>
    public double Spread { get; init; } = 3 * MathUtil.Deg;
    public int Pellets { get; init; } = 5;
    /// <summary>Recoil impulse [N·s] (a reduced .410 load: shot and gas).</summary>
    public double Recoil { get; init; } = 2.5;
    /// <summary>How far the bang carries for a creature [m] (through walls up to half of it).</summary>
    public double HeardRange { get; init; } = 30;
}

public sealed class Shotgun
{
    public Shotgun(ShotgunParams p)
    {
        Params = p;
        Shells = p.Shells;
    }

    public ShotgunParams Params { get; }
    public int Shells { get; private set; }
    public int Fired { get; private set; }
    public bool Loaded => Shells > 0;

    /// <summary>Takes a shell; false when empty.</summary>
    internal bool Spend()
    {
        if (Shells <= 0) return false;
        Shells--;
        Fired++;
        return true;
    }

    /// <summary>Pellet directions in the body frame: one along the axis, the rest on a ring at the spread.</summary>
    public Vec3[] PelletDirections()
    {
        int n = Math.Max(1, Params.Pellets);
        var d = new Vec3[n];
        d[0] = Vec3.UnitX;
        double s = Math.Tan(Params.Spread);
        for (int i = 1; i < n; i++)
        {
            double a = 2 * Math.PI * (i - 1) / (n - 1);
            d[i] = new Vec3(1, s * Math.Cos(a), s * Math.Sin(a)).Normalized();
        }
        return d;
    }
}
