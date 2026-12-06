using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Protocol;

/// <summary>
/// The line laser next to the camera, in the robot's body frame: camera centre <see cref="C"/> looking along
/// <see cref="F"/> (the dToF mount, pitched down), laser <see cref="Baseline"/> to the left at <see cref="L"/>, its fan
/// vertical and toed in to cross the optical axis at the cross distance; <see cref="N"/> is the laser plane's normal.
/// Shared by the robot (where the light goes) and the base station (triangulation). Reference: <c>laserGeom(P, db, dtoe)</c>.
/// </summary>
public readonly record struct LaserGeometry(Vec3 F, Vec3 Ly, Vec3 Up, Vec3 C, Vec3 L, Vec3 D, Vec3 N, double Baseline)
{
    /// <param name="mount">Camera (= dToF) position in the body frame [m].</param>
    /// <param name="depression">Downward pitch of the camera [rad].</param>
    /// <param name="baselineError">Calibration error of the baseline [m].</param>
    /// <param name="toeError">Calibration error of the toe-in, about the camera's up axis [rad].</param>
    public static LaserGeometry Of(Vec3 mount, double depression, double baseline, double crossDistance, double baselineError = 0, double toeError = 0)
    {
        double cd = Math.Cos(depression), sd = Math.Sin(depression);
        Vec3 f = new(cd, 0, -sd), ly = new(0, 1, 0), up = new(sd, 0, cd);
        double b = baseline + baselineError;
        Vec3 l = mount + ly * b;
        Vec3 d = (f * crossDistance - ly * b).Normalized();
        if (toeError != 0)
        {
            double cs = Math.Cos(toeError), sn = Math.Sin(toeError);
            d = (d * cs + Vec3.Cross(up, d) * sn + up * (Vec3.Dot(up, d) * (1 - cs))).Normalized();
        }
        Vec3 n = Vec3.Cross(up, d).Normalized();
        return new LaserGeometry(f, ly, up, mount, l, d, n, b);
    }
}
