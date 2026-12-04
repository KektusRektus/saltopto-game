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
    /// <summary>Height of the foot point the robot reports above the floor it stands on [m].</summary>
    public double FootSole { get; init; }

    /// <summary>Loop closure: back within <see cref="LoopRadius"/> of a spot passed <see cref="LoopGap"/> metres of path ago.</summary>
    public bool LoopClose { get; init; } = true;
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
