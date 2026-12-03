using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>Which ST multizone dToF chip. L8 (VL53L8CX) has a stronger VCSEL: ~285 vs ~170 cm under ambient light.</summary>
public enum TofModel { L5, L8 }

/// <summary>Autonomous: integrates for <see cref="TofParams.IntegrationTime"/>; continuous: for the whole frame period
/// (more range, less noise, much more motion blur while spinning).</summary>
public enum TofRangingMode { Autonomous, Continuous }

/// <summary>dToF sensor setup. Reference: <c>tofDep, tofFov, tofZones, tofAmbientRange, tofModel, tofMode, tofInt, tofPos</c>.</summary>
public sealed record TofParams
{
    /// <summary>Downward tilt of the optical axis [rad].</summary>
    public double Depression { get; init; } = 15 * MathUtil.Deg;
    /// <summary>Square field of view [rad].</summary>
    public double FieldOfView { get; init; } = 45 * MathUtil.Deg;
    /// <summary>Zones per side: 8 (8x8 at 15 Hz) or 4 (4x4 at 60 Hz).</summary>
    public int Zones { get; init; } = 8;
    /// <summary>Range limit set by ambient light for a white target [m] (4 = dark indoors).</summary>
    public double AmbientRange { get; init; } = 4.0;
    public TofModel Model { get; init; } = TofModel.L5;
    public TofRangingMode Mode { get; init; } = TofRangingMode.Autonomous;
    /// <summary>Integration time in autonomous mode [s].</summary>
    public double IntegrationTime { get; init; } = 0.02;
    /// <summary>Sensor position in the body frame [m].</summary>
    public Vec3 Position { get; init; } = new(0.025, 0, 0.02);
}

/// <summary>
/// Effective integration window and what it does to range and noise (reference: 20 ms, the old fixed model).
/// Ambient-limited SNR ~ signal * sqrt(t) / sqrt(ambient), signal ~ 1/r^2, so range ~ t^(1/4) and noise ~ t^(-1/2).
/// Reference: <c>tofOpt(P)</c>.
/// </summary>
public readonly record struct TofOptics(double Period, double IntegrationTime, double Range, double NoiseK, double Duty, bool L8)
{
    public static TofOptics From(TofParams p)
    {
        double per = p.Zones == 8 ? 1.0 / 15 : 1.0 / 60;
        double ti = p.Mode == TofRangingMode.Continuous ? per * 0.95 : Math.Min(p.IntegrationTime, per * 0.95);
        bool l8 = p.Model == TofModel.L8;
        double amb = p.AmbientRange >= 4 ? 4 : Math.Min(4, p.AmbientRange * (l8 ? 285.0 / 170 : 1));
        return new TofOptics(per, ti, Math.Min(4, amb * Math.Pow(ti / 0.02, 0.25)), Math.Sqrt(0.02 / ti) * (l8 ? 0.8 : 1), ti / per, l8);
    }

    /// <summary>Average electrical power [W]: idle plus laser/SPAD array while integrating. Reference: <c>tofPower(P)</c>.</summary>
    public static double Power(TofParams p)
    {
        TofOptics o = From(p);
        return 0.012 + (o.L8 ? 0.2 : 0.3) * o.Duty + 0.02;
    }
}
