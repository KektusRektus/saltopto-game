using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

/// <summary>
/// Periodic 2D value noise (period 64) with smoothstep interpolation, so there are no seams at negative coordinates.
/// Reference: <c>Terrain._noise(rng)</c>; consumes 64*64 draws from the RNG.
/// </summary>
public sealed class ValueNoise
{
    private const int G = 64;
    private readonly float[] _g = new float[G * G]; // Float32Array in the reference: values are rounded to float32

    public ValueNoise(Rng rng)
    {
        for (int i = 0; i < _g.Length; i++) _g[i] = (float)rng.NextDouble();
    }

    public double Sample(double x, double y)
    {
        double xf0 = Math.Floor(x), yf0 = Math.Floor(y);
        double xf = x - xf0, yf = y - yf0;
        int xi = (int)(((xf0 % G) + G) % G), yi = (int)(((yf0 % G) + G) % G);
        int xj = (xi + 1) % G, yj = (yi + 1) % G;
        // Read as double: JS does all arithmetic in double, C# would subtract two floats in float precision.
        double a = _g[yi * G + xi], b = _g[yi * G + xj], c = _g[yj * G + xi], d = _g[yj * G + xj];
        double u = Smooth(xf), v = Smooth(yf);
        return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
    }

    private static double Smooth(double t) => t * t * (3 - 2 * t);
}
