using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Protocol;

/// <summary>
/// Pose correction from the base station's map: x' = Rz(<see cref="Theta"/>) x + <see cref="Translation"/>, applied to the
/// robot's raw odometry. Reference: <c>corrA</c> / <c>matcher.t, matcher.th</c>.
/// </summary>
public readonly record struct MapCorrection(Vec3 Translation, double Theta)
{
    public static readonly MapCorrection Zero = new(Vec3.Zero, 0);
    public bool IsZero => Theta == 0 && Translation.X == 0 && Translation.Y == 0 && Translation.Z == 0;
}

/// <summary>Anything that goes over the radio. <see cref="Bytes"/> sets the airtime.</summary>
public abstract class Packet
{
    /// <summary>Robot time when the packet was made [s].</summary>
    public required double Time { get; init; }
    public abstract int Bytes { get; }
}

/// <summary>
/// One dToF frame as sent by the robot: per zone a status byte and ~5 bytes per target, plus the robot's own pose
/// estimate. No truth. Reference: the frame object of <c>ToF.capture</c> minus its truth fields.
/// </summary>
public sealed class TofPacket : Packet
{
    public const int MaxTargets = 4;

    public required int Sequence { get; init; }
    public required int Zones { get; init; }
    public required double FieldOfView { get; init; }
    public required double Depression { get; init; }
    /// <summary>Sensor position in the body frame [m].</summary>
    public required Vec3 MountPosition { get; init; }
    public required float[] Ranges { get; init; }
    public required byte[] Valid { get; init; }
    public required byte[] TargetCount { get; init; }
    public required float[] TargetDistance { get; init; }
    public required float[] TargetSigma { get; init; }
    public required float[] TargetSignal { get; init; }
    public required float[] TargetReflectance { get; init; }
    /// <summary>The robot's estimate when the frame was taken (with <see cref="AppliedCorrection"/> already in it).</summary>
    public required Vec3 EstimatedPosition { get; init; }
    public required Quat EstimatedAttitude { get; init; }
    /// <summary>Gyro rate magnitude [rad/s]: a spinning robot smears its zones.</summary>
    public required double GyroRate { get; init; }
    /// <summary>How often the robot's estimator was restarted (it then starts again from scratch).</summary>
    public required int ResetCount { get; init; }
    /// <summary>The base station's correction the robot had applied to its estimate, if any.</summary>
    public required MapCorrection? AppliedCorrection { get; init; }
    /// <summary>In stance: where the robot believes its foot is, relative to <see cref="EstimatedPosition"/> (leg
    /// encoder and attitude, the foot pinned at touchdown) [m]. Null in flight. Not in the reference.</summary>
    public Vec3? StanceFoot { get; init; }

    /// <summary>Header (pose, time) 36 bytes, a status byte per zone and 5 bytes per target. Reference: <c>Link.push</c>.</summary>
    public override int Bytes
    {
        get
        {
            int b = 36 + Zones * Zones;
            for (int k = 0; k < Zones * Zones; k++) b += 5 * TargetCount[k];
            if (StanceFoot is not null) b += 13; // a flag byte and three floats
            return b;
        }
    }
}
