using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>1S LiHV cell: open-circuit voltage curve and internal resistance. Reference: <c>ocv(soc)</c> and the battery
/// lines of <c>Robot.step</c>.</summary>
public sealed class Battery
{
    private static readonly (double Soc, double V)[] Ocv =
    {
        (0, 3.30), (0.05, 3.45), (0.1, 3.60), (0.2, 3.70), (0.4, 3.80), (0.6, 3.90), (0.8, 4.05), (0.9, 4.15), (1, 4.35),
    };

    private readonly double _capacityAh, _rInt;
    private double _lastPower;
    private double? _lastVoltage;

    public Battery(double capacityAh, double internalResistance)
    {
        _capacityAh = capacityAh;
        _rInt = internalResistance;
    }

    /// <summary>Debug only: the charge never drops (the use is still counted in <see cref="UsedMah"/>).</summary>
    public bool Infinite { get; set; }

    /// <summary>State of charge 0..1.</summary>
    public double Soc { get; private set; } = 1.0;
    /// <summary>Charge used [mAh].</summary>
    public double UsedMah { get; private set; }
    /// <summary>Terminal and open-circuit voltage of the current step [V].</summary>
    public double Voltage { get; private set; }
    public double OpenCircuitVoltage { get; private set; }
    /// <summary>Current of the last step [A].</summary>
    public double Current { get; private set; }

    public static double OpenCircuit(double soc)
    {
        soc = MathUtil.Clamp(soc, 0, 1);
        for (int i = 1; i < Ocv.Length; i++)
        {
            if (soc <= Ocv[i].Soc)
            {
                var (s0, v0) = Ocv[i - 1];
                var (s1, v1) = Ocv[i];
                return v0 + (v1 - v0) * (soc - s0) / (s1 - s0);
            }
        }
        return 4.35;
    }

    /// <summary>Terminal voltage for this step, from last step's load (sag through the internal resistance).</summary>
    public double UpdateVoltage()
    {
        double vocv = OpenCircuit(Soc);
        double iLoad = _lastPower != 0 ? _lastPower / Math.Max(3.0, _lastVoltage is { } lv && lv != 0 ? lv : vocv) : 0.5;
        Voltage = Math.Max(3.0, vocv - iLoad * _rInt);
        OpenCircuitVoltage = vocv;
        return Voltage;
    }

    /// <summary>Draws <paramref name="power"/> [W] at <paramref name="voltage"/> for <paramref name="dt"/> [s].</summary>
    public void Draw(double power, double voltage, double dt)
    {
        _lastPower = power;
        _lastVoltage = voltage;
        Current = power / voltage;
        if (!Infinite) Soc -= Current * dt / (_capacityAh * 3600);
        UsedMah += Current * dt / 3.6;
    }
}
