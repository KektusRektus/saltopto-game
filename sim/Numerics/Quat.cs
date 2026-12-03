using System;

namespace Saltopto.Sim.Numerics;

/// <summary>
/// Unit quaternion (W, X, Y, Z), rotating body to world. Body frame: x forward, y left, z up along the leg.
/// Mirrors <c>qmul, qnorm, qaxis, qint, yawOf, eulerOf</c> in reference/core.js operation for operation.
/// </summary>
public readonly record struct Quat(double W, double X, double Y, double Z)
{
    public static readonly Quat Identity = new(1, 0, 0, 0);

    /// <summary>Hamilton product a*b (apply b, then a). Reference: <c>qmul(a, b)</c>.</summary>
    public static Quat operator *(Quat a, Quat b) => new(
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

    /// <summary>Reference: <c>qnorm(q)</c>.</summary>
    public Quat Normalized()
    {
        double l = MathUtil.OrOne(MathUtil.Hypot(W, X, Y, Z));
        return new(W / l, X / l, Y / l, Z / l);
    }

    /// <summary>Rotation by <paramref name="angle"/> [rad] about <paramref name="axis"/> (normalised here). Reference: <c>qaxis(ax, ang)</c>.</summary>
    public static Quat FromAxisAngle(Vec3 axis, double angle)
    {
        double s = Math.Sin(angle / 2);
        Vec3 n = axis.Normalized();
        return new(Math.Cos(angle / 2), n.X * s, n.Y * s, n.Z * s);
    }

    /// <summary>
    /// Advance the orientation by body angular rate <paramref name="omegaBody"/> [rad/s] over <paramref name="dt"/> [s].
    /// Reference: <c>qint(q, w, dt)</c>.
    /// </summary>
    public Quat Integrate(Vec3 omegaBody, double dt)
    {
        double a = omegaBody.Length * dt;
        if (a < 1e-12) return this;
        return (this * FromAxisAngle(omegaBody, a)).Normalized();
    }

    /// <summary>Heading about world z [rad]. Reference: <c>yawOf(q)</c>.</summary>
    public double Yaw => Math.Atan2(2 * (W * Z + X * Y), 1 - 2 * (Y * Y + Z * Z));

    /// <summary>Roll, pitch, yaw [rad] (ZYX convention). Reference: <c>eulerOf(q)</c>.</summary>
    public (double Roll, double Pitch, double Yaw) ToEuler() => (
        Math.Atan2(2 * (W * X + Y * Z), 1 - 2 * (X * X + Y * Y)),
        Math.Asin(MathUtil.Clamp(2 * (W * Y - Z * X), -1, 1)),
        Math.Atan2(2 * (W * Z + X * Y), 1 - 2 * (Y * Y + Z * Z)));

    public override string ToString() => $"({W:R}, {X:R}, {Y:R}, {Z:R})";
}
