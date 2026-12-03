using System;

namespace Saltopto.Sim.Numerics;

/// <summary>
/// 3x3 matrix, row-major like the reference's flat 9-element arrays (M01 = row 0, column 1).
/// Mirrors <c>qmat, mv, mtv, rotZYX</c> in reference/core.js.
/// </summary>
public readonly record struct Mat3(
    double M00, double M01, double M02,
    double M10, double M11, double M12,
    double M20, double M21, double M22)
{
    public static readonly Mat3 Identity = new(1, 0, 0, 0, 1, 0, 0, 0, 1);

    /// <summary>Rotation matrix body -> world. Reference: <c>qmat(q)</c>.</summary>
    public static Mat3 FromQuat(Quat q)
    {
        double w = q.W, x = q.X, y = q.Y, z = q.Z;
        return new(
            1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y));
    }

    /// <summary>Rotation world &lt;- local from yaw (z), pitch (y), roll (x) [rad]. Reference: <c>rotZYX(yaw, pitch, roll)</c>.</summary>
    public static Mat3 FromYawPitchRoll(double yaw, double pitch, double roll)
    {
        double cy = Math.Cos(yaw), sy = Math.Sin(yaw), cp = Math.Cos(pitch), sp = Math.Sin(pitch), cr = Math.Cos(roll), sr = Math.Sin(roll);
        return new(
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr);
    }

    /// <summary>M v. Reference: <c>mv(m, v)</c>.</summary>
    public static Vec3 operator *(Mat3 m, Vec3 v) => new(
        m.M00 * v.X + m.M01 * v.Y + m.M02 * v.Z,
        m.M10 * v.X + m.M11 * v.Y + m.M12 * v.Z,
        m.M20 * v.X + m.M21 * v.Y + m.M22 * v.Z);

    /// <summary>Mᵀ v (world -> body for a rotation). Reference: <c>mtv(m, v)</c>.</summary>
    public Vec3 TransposeMultiply(Vec3 v) => new(
        M00 * v.X + M10 * v.Y + M20 * v.Z,
        M01 * v.X + M11 * v.Y + M21 * v.Z,
        M02 * v.X + M12 * v.Y + M22 * v.Z);

    /// <summary>Element i of the reference's flat row-major array.</summary>
    public double this[int i] => i switch
    {
        0 => M00, 1 => M01, 2 => M02,
        3 => M10, 4 => M11, 5 => M12,
        6 => M20, 7 => M21, 8 => M22,
        _ => throw new ArgumentOutOfRangeException(nameof(i)),
    };
}
