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
    /// <summary>A walker's feet in the body frame from its joint encoders (FL, FR, HL, HR) [m], for the operator's
    /// picture of the robot. Null on a hopper. Not in the reference.</summary>
    public Vec3[]? Feet { get; init; }
    /// <summary>Bit i: walker leg i stands.</summary>
    public byte FeetStance { get; init; }

    /// <summary>Header (pose, time) 36 bytes, a status byte per zone and 5 bytes per target. Reference: <c>Link.push</c>.</summary>
    public override int Bytes
    {
        get
        {
            int b = 36 + Zones * Zones;
            for (int k = 0; k < Zones * Zones; k++) b += 5 * TargetCount[k];
            if (StanceFoot is not null) b += 13; // a flag byte and three floats
            if (Feet is not null) b += 1 + 6 * Feet.Length; // stance bits and three int16 mm per foot
            return b;
        }
    }
}

/// <summary>
/// One camera still as sent by the robot: the 80x60 thumbnail (a ~2.5 kB JPEG on the air), the on-board vegetation
/// label and confidence per tile, how it was exposed, and the robot's pose estimate when it was taken. The full
/// picture stays on the robot's microSD card. Reference: the packet of <c>Camera.capture</c>.
/// </summary>
public sealed class CameraPacket : Packet
{
    /// <summary>Still number on the robot (1, 2, ...).</summary>
    public required int Sequence { get; init; }
    public required int ThumbWidth { get; init; }
    public required int ThumbHeight { get; init; }
    /// <summary>8-bit RGB, row 0 at the top.</summary>
    public required byte[] Thumb { get; init; }
    public required int TilesX { get; init; }
    public required int TilesY { get; init; }
    /// <summary>Per tile: 1 vegetation, 0 not, -1 cannot say.</summary>
    public required sbyte[] Labels { get; init; }
    public required float[] Confidence { get; init; }
    /// <summary>Total gain (1 = 2 ms at unity analog gain).</summary>
    public required double Gain { get; init; }
    public required bool Led { get; init; }
    /// <summary>Expected motion blur [px].</summary>
    public required double BlurPx { get; init; }
    public required double HorizontalFov { get; init; }
    /// <summary>Rolling-shutter readout time [s].</summary>
    public required double Readout { get; init; }
    /// <summary>Taken at the top of a hop (else standing).</summary>
    public required bool AtApex { get; init; }
    /// <summary>Camera position in the body frame [m] and downward tilt [rad] (it sits with the dToF).</summary>
    public required Vec3 MountPosition { get; init; }
    public required double Depression { get; init; }
    public required Vec3 EstimatedPosition { get; init; }
    public required Quat EstimatedAttitude { get; init; }
    /// <summary>Gyro [rad/s, body frame] when it was taken.</summary>
    public required Vec3 Gyro { get; init; }
    public required int ResetCount { get; init; }
    public required MapCorrection? AppliedCorrection { get; init; }

    /// <summary>Header, two bytes per tile and the thumbnail. Reference: <c>bytes: 16 + GX * GY * 2 + 2500</c>.</summary>
    public override int Bytes => 16 + TilesX * TilesY * 2 + 2500;
}

/// <summary>
/// One laser line frame: for every camera row the column of the line's peak (sub-pixel, NaN = no line in that row),
/// with the geometry as calibrated and the robot's own pose estimate. The base station triangulates the points.
/// Reference: the <c>kind: 'laser'</c> packet of <c>LaserLine.capture</c>.
/// </summary>
public sealed class LaserPacket : Packet
{
    public required int Sequence { get; init; }
    public required int Width { get; init; }
    public required int Height { get; init; }
    /// <summary>Peak column per row [px], NaN where the row saw no line.</summary>
    public required float[] Rows { get; init; }
    public required double HorizontalFov { get; init; }
    /// <summary>Rolling shutter readout of the frame [s].</summary>
    public required double Readout { get; init; }
    /// <summary>The laser and camera as calibrated (what the base triangulates with).</summary>
    public required LaserGeometry Geometry { get; init; }
    public required Vec3 EstimatedPosition { get; init; }
    public required Quat EstimatedAttitude { get; init; }
    public required Vec3 EstimatedVelocity { get; init; }
    /// <summary>Gyro [rad/s, body frame].</summary>
    public required Vec3 Gyro { get; init; }
    public required int ResetCount { get; init; }
    public required MapCorrection? AppliedCorrection { get; init; }
    public override int Bytes => 40 + Height * 2;
}
