using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

/// <param name="Name">Display name.</param>
/// <param name="Reflectance">Reflectance at 940 nm (what the dToF sensor sees), 0..1. Assumed values.</param>
/// <param name="Color">Linear RGB 0..1 for rendering and camera stills.</param>
public sealed record Material(string Name, double Reflectance, Vec3 Color);

/// <summary>Material table. Indices are stored in the heightfield and in primitives. Reference: <c>MATS</c>.</summary>
public static class Materials
{
    public const int Dirt = 0, Gravel = 1, DarkRock = 2, Concrete = 3, TallGrass = 4, RustySteel = 5, Brick = 6,
        Rubber = 7, Water = 8, BlueHdpe = 9, Wood = 10, Foliage = 11, PaintedSteel = 12, ConcreteFloor = 13, Unknown = 14;

    public static readonly IReadOnlyList<Material> All = new[]
    {
        new Material("dirt", 0.30, new(0.42, 0.34, 0.25)),
        new Material("gravel", 0.35, new(0.55, 0.52, 0.48)),
        new Material("dark rock", 0.18, new(0.30, 0.29, 0.28)),
        new Material("concrete", 0.55, new(0.66, 0.64, 0.60)),
        new Material("tall grass", 0.45, new(0.33, 0.43, 0.20)),      // porous layer
        new Material("rusty steel", 0.45, new(0.47, 0.26, 0.15)),
        new Material("brick", 0.40, new(0.58, 0.30, 0.22)),
        new Material("rubber", 0.04, new(0.07, 0.07, 0.08)),          // black tyre: almost invisible to dToF
        new Material("water", 0.02, new(0.20, 0.24, 0.26)),           // puddle: specular, almost no return
        new Material("blue HDPE", 0.60, new(0.10, 0.30, 0.62)),
        new Material("wood", 0.45, new(0.55, 0.40, 0.24)),
        new Material("foliage", 0.50, new(0.22, 0.38, 0.14)),         // leaves are bright in near-IR
        new Material("painted steel", 0.55, new(0.45, 0.52, 0.55)),
        new Material("concrete floor", 0.50, new(0.52, 0.51, 0.48)),
        new Material("???", 0.07, new(0.10, 0.10, 0.12)),             // whatever lives down there: dull, absorbs IR
    };
}
