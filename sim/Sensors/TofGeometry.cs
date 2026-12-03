using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>A measured point: where a zone's closest target is in the world, for a given robot pose.</summary>
public readonly record struct TofPoint(Vec3 Position, double Range, int Zone);

/// <summary>
/// Zone geometry of the dToF: centre ray of each zone and the measured points of a frame. Reference: <c>framePoints</c>.
/// The base station will need this on the packet side (M5); it uses no truth.
/// </summary>
public static class TofGeometry
{
    /// <summary>Unit direction of the centre of zone (row <paramref name="i"/>, column <paramref name="j"/>) in the body frame.</summary>
    public static Vec3 ZoneDirection(int zones, double fov, double depression, int i, int j)
    {
        double zw = fov / zones;
        double az = (j - (zones - 1) / 2.0) * zw, el = ((zones - 1) / 2.0 - i) * zw;
        Vec3 d0 = new Vec3(1, -Math.Tan(az), Math.Tan(el)).Normalized();
        double cd = Math.Cos(depression), sd = Math.Sin(depression);
        return new Vec3(d0.X * cd + d0.Z * sd, d0.Y, -d0.X * sd + d0.Z * cd);
    }

    /// <summary>Points of the valid zones (closest target), placed with the robot pose <paramref name="position"/>,
    /// <paramref name="attitude"/> (on the base station: the estimate sent with the frame).</summary>
    public static List<TofPoint> Points(TofFrame f, Vec3 position, Quat attitude)
    {
        int n = f.Zones;
        Mat3 r = Mat3.FromQuat(attitude);
        Vec3 o = position + r * f.MountPosition;
        var points = new List<TofPoint>(n * n);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                int k = i * n + j;
                if (f.Valid[k] == 0) continue;
                Vec3 d = r * ZoneDirection(n, f.FieldOfView, f.Depression, i, j);
                points.Add(new TofPoint(o + d * f.Ranges[k], f.Ranges[k], k));
            }
        return points;
    }
}
