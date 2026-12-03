using System;

namespace Saltopto.Sim.Numerics;

/// <summary>
/// Seeded random number generator: mulberry32, bit-identical to <c>mulberry32</c> in reference/core.js.
/// Every subsystem owns its own instance (see docs/ARCHITECTURE.md, "Determinism and RNG").
/// Never use System.Random in simulation code.
/// </summary>
public sealed class Rng
{
    private uint _state;

    /// <param name="seed">Same value the reference passes to <c>mulberry32(seed)</c> (JS coerces it to int32).</param>
    public Rng(int seed)
    {
        _state = unchecked((uint)seed);
    }

    /// <summary>Uniform double in [0, 1), 32 bits of randomness. Reference: the function returned by <c>mulberry32</c>.</summary>
    public double NextDouble()
    {
        unchecked
        {
            _state += 0x6D2B79F5u;
            uint a = _state;
            uint t = (a ^ (a >> 15)) * (1u | a);
            t = (t + (t ^ (t >> 7)) * (61u | t)) ^ t;
            return (t ^ (t >> 14)) / 4294967296.0;
        }
    }

    /// <summary>Standard normal sample (Box-Muller, cosine branch). Reference: <c>gauss(rng)</c>; consumes at least two draws.</summary>
    public double NextGaussian()
    {
        double u = 0, v = 0;
        while (u == 0) u = NextDouble();
        while (v == 0) v = NextDouble();
        return Math.Sqrt(-2 * Math.Log(u)) * Math.Cos(2 * Math.PI * v);
    }
}
