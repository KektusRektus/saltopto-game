using Saltopto.Sim.Numerics;

namespace Saltopto.Base;

/// <summary>
/// Base station settings. Every feature is a switch so a tech tree can unlock it (docs/DESIGN.md, "Progression").
/// Defaults are the reference's <c>defaultParams()</c> (mapRes, coneCarve, scanMatch, sm*, loop*, smUplink*).
/// </summary>
public sealed record BaseStationParams
{
    /// <summary>Map cell size [m]. Under 3 cm a 5 cm companion map does the scan matching (reference: <c>newNav</c>).</summary>
    public double MapResolution { get; init; } = 0.05;
    /// <summary>Minimum spacing of the laser point cloud (its averaging cell) [m]. The reference used 3 mm (~11 points
    /// per cm² of a swept surface); 2 cm (one point per 4 cm²) still draws the shape of
    /// things at about 1/40 of the points.</summary>
    public double LaserSpacing { get; init; } = 0.02;
    /// <summary>Carve the whole zone cone, not just its axis.</summary>
    public bool ConeCarving { get; init; } = true;

    /// <summary>Register frames to the map and correct the drifting odometry.</summary>
    public bool ScanMatch { get; init; } = true;
    /// <summary>Frames per registration batch.</summary>
    public int Batch { get; init; } = 6;
    /// <summary>Minimum information (eigenvalue of the x, y, yaw normal matrix) to move along a direction.</summary>
    public double MinInformation { get; init; } = 20;
    /// <summary>Fraction of each registration step applied.</summary>
    public double Gain { get; init; } = 0.6;
    /// <summary>Per-frame floor height refinement.</summary>
    public bool FrameZ { get; init; } = true;

    /// <summary>Stance floor fix: while standing, the robot's foot rests on the floor, so the floor the map shows
    /// under the foot sets the height (within <see cref="StanceFloorReach"/>, far beyond the registration's 12 cm).
    /// Not in the reference (docs/LOCALIZATION.md); off by default so the golden tests stay the reference's.</summary>
    public bool StanceFloor { get; init; }
    /// <summary>Horizontal radius around the foot searched for floor cells [m].</summary>
    public double StanceFloorRadius { get; init; } = 0.25;
    /// <summary>Largest height error the stance floor fix corrects [m].</summary>
    public double StanceFloorReach { get; init; } = 0.4;
    /// <summary>How much nearer floors are preferred: a height band's cell count is weighted by a Gaussian of this
    /// width around the current estimate [m].</summary>
    public double StanceFloorPrior { get; init; } = 0.12;
    /// <summary>Cells nearer the foot count more: weight by a Gaussian of this width of the horizontal distance [m].</summary>
    public double StanceFloorSpread { get; init; } = 0.1;
    /// <summary>Spin scan: the frames of a spin in place are held back, registered to the map as one 360 degree scan
    /// and only then inserted. Not in the reference (docs/LOCALIZATION.md); off by default.</summary>
    public bool SpinScan { get; init; }
    /// <summary>Gyro rate above which a standing robot counts as spinning [rad/s].</summary>
    public double SpinScanMinRate { get; init; } = 0.5;
    /// <summary>A spin that turned less than this is inserted frame batch by batch as usual [rad].</summary>
    public double SpinScanMinTurn { get; init; } = 300 * MathUtil.Deg;
    /// <summary>A longer spin is registered in parts (96 frames: 6.4 s at 15 Hz, 1.5 turns at 1.5 rad/s).</summary>
    public int SpinScanMaxFrames { get; init; } = 96;
    /// <summary>Largest correction a spin scan may make [m, rad].</summary>
    public double SpinScanMaxTranslation { get; init; } = 0.3;
    public double SpinScanMaxRotation { get; init; } = 6 * MathUtil.Deg;
    /// <summary>Minimum information (smallest eigenvalue of x, y, yaw) for a spin scan to move the pose at all.</summary>
    public double SpinScanMinInformation { get; init; } = 100;
    /// <summary>Pose graph: every batch is a node tied to the next by odometry; anchored spins and loop closures
    /// add constraints, and solving the graph moves the whole path (and rebuilds the map) instead of the reference's
    /// spreading of a loop correction along the path. Not in the reference (docs/LOCALIZATION.md); off by default.</summary>
    public bool PoseGraph { get; init; }
    /// <summary>How firmly a spin registered to the anchors holds its node [m, m, rad].</summary>
    public double AnchorSigmaXy { get; init; } = 0.01;
    public double AnchorSigmaYaw { get; init; } = 0.3 * MathUtil.Deg;
    /// <summary>Height of the foot point the robot reports above the floor it stands on [m].</summary>
    public double FootSole { get; init; }

    /// <summary>Loop closure: back within <see cref="LoopRadius"/> of a spot passed <see cref="LoopGap"/> metres of path ago.</summary>
    public bool LoopClose { get; init; } = true;
    /// <summary>Flag dToF returns from moving things (<see cref="Mapping.MotionDetector"/>). Not in the reference; on in
    /// the game.</summary>
    public bool DetectMotion { get; init; }
    public double LoopGap { get; init; } = 6;
    public double LoopRadius { get; init; } = 1.2;
    /// <summary>Smaller closures are left to the sequential matcher [m, rad].</summary>
    public double LoopMinTranslation { get; init; } = 0.12;
    public double LoopMinRotation { get; init; } = 2.5 * MathUtil.Deg;

    /// <summary>Prepare a display snapshot of the map every this many batches (0: never). The display filters cache
    /// plane fits that scan matching also reads, so the snapshot is taken here, at moments fixed by the packets, and
    /// never by the renderer at frame-rate times: that keeps a run deterministic. Off for the golden tests (the
    /// reference draws at its own times).</summary>
    public int DisplayEveryBatches { get; init; }

    /// <summary>Send the correction back to the robot (the radio does the sending, every 0.5 s if it changed).</summary>
    public bool Uplink { get; init; } = true;
}
