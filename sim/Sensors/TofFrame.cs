using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>
/// One dToF frame: per zone (row-major, row 0 at the top, column 0 on the left) up to <see cref="MaxTargets"/>
/// targets, closest first, like the sensor's multi-target output. Arrays are float32, as on the wire.
/// Truth fields are for the debug view and for scoring only; the base station must never read them.
/// </summary>
public sealed class TofFrame
{
    public const int MaxTargets = 4;

    public required double Time { get; init; }
    public required int Sequence { get; init; }
    public required int Zones { get; init; }
    public required double FieldOfView { get; init; }
    public required double Depression { get; init; }
    /// <summary>Sensor position in the body frame [m].</summary>
    public required Vec3 MountPosition { get; init; }

    /// <summary>Closest target per zone [m]; valid where <see cref="Valid"/> is 1.</summary>
    public required float[] Ranges { get; init; }
    public required byte[] Valid { get; init; }
    /// <summary>Targets per zone (0..<see cref="MaxTargets"/>), and per zone and target: distance [m], sigma (range
    /// uncertainty) [m], signal (mean reflectance / r^2 over the zone), reflectance estimate.</summary>
    public required byte[] TargetCount { get; init; }
    public required float[] TargetDistance { get; init; }
    public required float[] TargetSigma { get; init; }
    public required float[] TargetSignal { get; init; }
    public required float[] TargetReflectance { get; init; }
    /// <summary>Zones that saw something, but too dark or too far to range.</summary>
    public required int DroppedDark { get; init; }
    public required int ValidCount { get; init; }
    public required double MinRange { get; init; }
    public required double MaxRange { get; init; }

    /// <summary>On board: the estimator's pose when the frame was taken, and the gyro rate magnitude [rad/s].</summary>
    public required Vec3 EstimatedPosition { get; init; }
    public required Quat EstimatedAttitude { get; init; }
    public required double GyroRate { get; init; }

    // ---- truth (debug and scoring only)
    public required Vec3 TrueOrigin { get; init; }
    public required Vec3 TruePosition { get; init; }
    public required Quat TrueAttitude { get; init; }
    /// <summary>World point of the closest sub-ray hit per zone (x, y, z).</summary>
    public required float[] TrueHits { get; init; }
    /// <summary>Material of that hit per zone, -1 for none.</summary>
    public required sbyte[] TrueMaterials { get; init; }
    /// <summary>Per zone and target: 1 if most of its returns came from vegetation.</summary>
    public required byte[] TrueVegetation { get; init; }

    /// <summary>What goes over the radio: everything but the truth.</summary>
    public Protocol.TofPacket ToPacket(int resetCount, Protocol.MapCorrection? appliedCorrection, Vec3? stanceFoot = null,
        Vec3[]? feet = null, byte feetStance = 0) => new()
    {
        Time = Time, Sequence = Sequence, Zones = Zones, FieldOfView = FieldOfView, Depression = Depression, MountPosition = MountPosition,
        Ranges = Ranges, Valid = Valid, TargetCount = TargetCount, TargetDistance = TargetDistance, TargetSigma = TargetSigma,
        TargetSignal = TargetSignal, TargetReflectance = TargetReflectance, EstimatedPosition = EstimatedPosition,
        EstimatedAttitude = EstimatedAttitude, GyroRate = GyroRate, ResetCount = resetCount, AppliedCorrection = appliedCorrection,
        StanceFoot = stanceFoot, Feet = feet, FeetStance = feetStance,
    };
}
