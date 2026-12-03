namespace Saltopto.Sim.Numerics;

/// <summary>2D point or vector in the horizontal plane [m]: x east, y north.</summary>
public readonly record struct Vec2(double X, double Y)
{
    public override string ToString() => $"({X:R}, {Y:R})";
}
