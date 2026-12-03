namespace Saltopto.Sim.Numerics;

/// <summary>2D point or vector in the horizontal plane [m]: x east, y north.</summary>
public readonly record struct Vec2(double X, double Y)
{
    public static Vec2 operator +(Vec2 a, Vec2 b) => new(a.X + b.X, a.Y + b.Y);
    public static Vec2 operator -(Vec2 a, Vec2 b) => new(a.X - b.X, a.Y - b.Y);
    public static Vec2 operator *(Vec2 a, double s) => new(a.X * s, a.Y * s);

    /// <summary>Reference: <c>Math.hypot(x, y)</c>.</summary>
    public double Length => MathUtil.Hypot(X, Y);

    public override string ToString() => $"({X:R}, {Y:R})";
}
