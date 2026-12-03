using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>One prop: position and thrust direction in the body frame, spin sense (reaction torque sign).</summary>
public readonly record struct Prop(string Name, Vec3 Position, Vec3 Direction, double Spin);

/// <summary>
/// Four small tangential props on a ring ("ring" airframe): horizontal thrust for attitude only, first-order thrust
/// lag, voltage-dependent max thrust, drag-torque reaction. Reference: <c>PROPS(P)</c>, the motor-lag and prop lines of
/// <c>Robot.step</c>, <c>tMax</c>, <c>motorPower</c> and <c>allocation</c>.
/// </summary>
public sealed class PropRing
{
    private readonly HopperParams _p;
    private readonly double[] _thrust = new double[4];
    private readonly double[] _command = new double[4];

    public PropRing(HopperParams p)
    {
        _p = p;
        Props = new[]
        {
            new Prop("A", new(0, p.ArmRadius, p.ArmHeight), new(1, 0, 0), 1),
            new Prop("B", new(0, -p.ArmRadius, p.ArmHeight), new(-1, 0, 0), 1),
            new Prop("C", new(p.ArmRadius, 0, p.ArmHeight), new(0, 1, 0), 1),
            new Prop("D", new(-p.ArmRadius, 0, p.ArmHeight), new(0, -1, 0), 1),
        };
        Reset();
    }

    public Prop[] Props { get; }
    /// <summary>Actual thrust per motor [N].</summary>
    public ReadOnlySpan<double> Thrust => _thrust;
    /// <summary>Commanded thrust per motor [N] (set by the firmware).</summary>
    public ReadOnlySpan<double> Command => _command;
    /// <summary>Sum of all prop forces in the world frame, last step [N].</summary>
    public Vec3 TotalForce { get; private set; }

    public void Reset()
    {
        for (int i = 0; i < 4; i++) _thrust[i] = _command[i] = _p.ThrustIdle;
    }

    public void SetCommand(ReadOnlySpan<double> thrust) => thrust.CopyTo(_command);

    /// <summary>Max thrust per motor at battery voltage <paramref name="v"/> [N]. Reference: <c>tMax(V)</c>.</summary>
    public double MaxThrust(double v)
    {
        double r = v / _p.VRef;
        return _p.ThrustMaxRef * (r * r);
    }

    /// <summary>Electrical power of one motor at thrust <paramref name="t"/> [W]. Reference: <c>motorPower(T)</c>.</summary>
    public double MotorPower(double t) => t <= 0 ? 0 : _p.MotorPowerRef * Math.Pow(t / _p.MotorThrustRef, 1.5) + _p.MotorPowerIdle;

    /// <summary>Thrust follows the command with a first-order lag; slower from a low idle (rotor speed ~ sqrt(thrust)).</summary>
    public void UpdateLag(double dt)
    {
        for (int i = 0; i < 4; i++)
        {
            double tc = _command[i], t = _thrust[i];
            double sc = Math.Sqrt(_p.ThrustIdle / Math.Max(t, 0.0015));
            double tau = MathUtil.Clamp((tc > t ? _p.TauUp : _p.TauDown) * sc, 0.012, 0.09);
            _thrust[i] = t + (tc - t) * dt / tau;
        }
    }

    /// <summary>Adds the props' forces and torques (world frame, about the COM) to <paramref name="force"/> and <paramref name="torque"/>.</summary>
    public void AddForces(Mat3 r, ref Vec3 force, ref Vec3 torque)
    {
        Vec3 total = Vec3.Zero;
        for (int i = 0; i < 4; i++)
        {
            Prop pr = Props[i];
            Vec3 fw = r * (pr.Direction * _thrust[i]);
            total = total + fw;
            Vec3 rw = r * pr.Position;
            force = force + fw;
            torque = torque + Vec3.Cross(rw, fw);
            torque = torque + r * (pr.Direction * (-pr.Spin * _p.DragTorquePerThrust * _thrust[i]));
        }
        TotalForce = total;
    }

    /// <summary>Sum of the motors' electrical power [W].</summary>
    public double Power()
    {
        double pp = 0;
        for (int i = 0; i < 4; i++) pp += MotorPower(_thrust[i]);
        return pp;
    }

    /// <summary>
    /// Control allocation about point <paramref name="r0"/> (body): B (3x4, torque per newton of each prop) and its
    /// pseudo-inverse (4x3). Reference: <c>allocation(props, P, r0)</c>.
    /// </summary>
    public (double[,] B, double[,] PInv) Allocation(Vec3 r0)
    {
        var b = new double[3, 4];
        for (int k = 0; k < 4; k++)
        {
            Prop pr = Props[k];
            Vec3 t = Vec3.Cross(pr.Position - r0, pr.Direction) + pr.Direction * (-pr.Spin * _p.DragTorquePerThrust);
            b[0, k] = t.X;
            b[1, k] = t.Y;
            b[2, k] = t.Z;
        }
        var bbt = new double[9];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                double s = 0;
                for (int k = 0; k < 4; k++) s = s + b[i, k] * b[j, k];
                bbt[i * 3 + j] = s;
            }
        double[]? mi = Inverse3(bbt);
        var pinv = new double[4, 3];
        for (int k = 0; k < 4; k++)
            for (int j = 0; j < 3; j++)
                pinv[k, j] = mi is null ? 0 : b[0, k] * mi[j] + b[1, k] * mi[3 + j] + b[2, k] * mi[6 + j];
        return (b, pinv);
    }

    /// <summary>Inverse of a row-major 3x3 matrix, or null if singular. Reference: <c>inv3(m)</c>.</summary>
    public static double[]? Inverse3(double[] m)
    {
        double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
        double ca = e * i - f * h, cb = -(d * i - f * g), cc = d * h - e * g;
        double det = a * ca + b * cb + c * cc;
        if (Math.Abs(det) < 1e-18) return null;
        return new[]
        {
            ca / det, -(b * i - c * h) / det, (b * f - c * e) / det,
            cb / det, (a * i - c * g) / det, -(a * f - c * d) / det,
            cc / det, -(a * h - b * g) / det, (a * e - b * d) / det,
        };
    }
}
