using Godot;
using Saltopto.Sim.Numerics;

namespace Saltopto.Game;

/// <summary>
/// Converts simulation coordinates (x east, y north, z up; doubles) to Godot (X right, Y up, -Z forward; floats).
/// Mapping: Godot (X, Y, Z) = (sim x, sim z, -sim y). Both frames are right-handed, so rotations stay rotations.
/// The only place in the game that knows about this mapping.
/// </summary>
public static class SimConvert
{
    public static Vector3 ToGodot(Vec3 v) => new((float)v.X, (float)v.Z, (float)-v.Y);

    public static Vector3 ToGodot(Vec2 v, double z) => new((float)v.X, (float)z, (float)-v.Y);

    /// <summary>Rotation matrix: B = P R Pᵀ with P the axis mapping above.</summary>
    public static Basis ToGodot(Mat3 r)
    {
        // Rows of P R Pᵀ, written out (P: x->X, z->Y, y->-Z).
        double m00 = r.M00, m01 = r.M02, m02 = -r.M01;
        double m10 = r.M20, m11 = r.M22, m12 = -r.M21;
        double m20 = -r.M10, m21 = -r.M12, m22 = r.M11;
        // Godot's Basis takes columns.
        return new Basis(
            new Vector3((float)m00, (float)m10, (float)m20),
            new Vector3((float)m01, (float)m11, (float)m21),
            new Vector3((float)m02, (float)m12, (float)m22));
    }

    /// <summary>Godot vector to sim coordinates (inverse of <see cref="ToGodot(Vec3)"/>).</summary>
    public static Vec3 ToSim(Vector3 v) => new(v.X, -v.Z, v.Y);

    /// <summary>Horizontal part of a Godot vector in sim coordinates (x, y).</summary>
    public static Vec2 ToSimXY(Vector3 v) => new(v.X, -v.Z);

    public static Color ToColor(Vec3 rgb) => new((float)rgb.X, (float)rgb.Y, (float)rgb.Z);
}
