using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

public enum PrimType
{
    /// <summary>Oriented box: centre, half extents, rotation.</summary>
    Box,
    /// <summary>Solid cylinder: centre, unit axis, radius, half length.</summary>
    Cylinder,
    /// <summary>Hollow cylinder (tyre): like a cylinder with an inner radius.</summary>
    Ring,
    /// <summary>Porous sphere of foliage: rays pass with a probability given by the density.</summary>
    Leaf,
}

/// <summary>Axis-aligned bounding box [m].</summary>
public readonly record struct Aabb(double X0, double Y0, double Z0, double X1, double Y1, double Z1)
{
    public bool Contains(Vec3 p) => !(p.X < X0 || p.X > X1 || p.Y < Y0 || p.Y > Y1 || p.Z < Z0 || p.Z > Z1);
}

/// <summary>
/// A solid (or porous) 3D primitive in the level: walls, crates, barrels, pipes... Reference: the objects in
/// <c>Terrain.prims</c>. Only the centre can change after creation (via <see cref="Terrain.MovePrim"/>).
/// </summary>
public sealed class Prim
{
    public PrimType Type { get; init; }
    /// <summary>What it is ("wall", "crate", "thing", ...). Used by game logic and the review screen.</summary>
    public string Kind { get; init; } = "";
    public int Material { get; init; }
    public Vec3 Center { get; internal set; }

    /// <summary>Box: half extents along its local axes [m].</summary>
    public Vec3 HalfExtents { get; init; }
    /// <summary>Box: rotation local -> world.</summary>
    public Mat3 Rotation { get; init; } = Mat3.Identity;

    /// <summary>Cylinder/ring: unit axis.</summary>
    public Vec3 Axis { get; init; }
    /// <summary>Cylinder/ring: outer radius; leaf: sphere radius [m].</summary>
    public double Radius { get; init; }
    /// <summary>Ring: inner radius [m].</summary>
    public double InnerRadius { get; init; }
    /// <summary>Cylinder/ring: half length along the axis [m].</summary>
    public double HalfLength { get; init; }
    /// <summary>Leaf: density [1/m] (probability of a ray hit per metre of path).</summary>
    public double Density { get; init; }
    /// <summary>Porous prims (foliage) do not collide; rays may pass through.</summary>
    public bool Porous { get; init; }

    public Aabb Bounds { get; internal set; }
}
