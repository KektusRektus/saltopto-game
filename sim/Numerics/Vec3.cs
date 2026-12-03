namespace Saltopto.Sim.Numerics;

/// <summary>
/// 3D vector of doubles (SI units). World frame: x east, y north, z up.
/// Operations mirror reference/core.js (<c>add, sub, scl, dot, crs, len, nrm</c>) operation for operation,
/// so results are bit-identical.
/// </summary>
public readonly record struct Vec3(double X, double Y, double Z)
{
    public static readonly Vec3 Zero = new(0, 0, 0);
    public static readonly Vec3 UnitX = new(1, 0, 0);
    public static readonly Vec3 UnitY = new(0, 1, 0);
    public static readonly Vec3 UnitZ = new(0, 0, 1);

    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    /// <summary>Reference: <c>scl(a, s)</c>.</summary>
    public static Vec3 operator *(Vec3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3 operator *(double s, Vec3 a) => new(a.X * s, a.Y * s, a.Z * s);

    /// <summary>Reference: <c>dot(a, b)</c>.</summary>
    public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    /// <summary>Reference: <c>crs(a, b)</c>.</summary>
    public static Vec3 Cross(Vec3 a, Vec3 b) =>
        new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    /// <summary>Reference: <c>len(a)</c> (uses V8's hypot algorithm).</summary>
    public double Length => MathUtil.Hypot(X, Y, Z);

    /// <summary>Reference: <c>nrm(a)</c>. A zero vector stays zero (divides by 1).</summary>
    public Vec3 Normalized()
    {
        double l = MathUtil.OrOne(Length);
        return new(X / l, Y / l, Z / l);
    }

    public override string ToString() => $"({X:R}, {Y:R}, {Z:R})";
}
