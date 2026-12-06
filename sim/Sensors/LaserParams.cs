using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>Camera mode used for the laser line. Reference: <c>LASER_MODES</c>.</summary>
public enum LaserMode { Cif, Svga, Uxga }

/// <summary>Calibration left over after the checkerboard. Reference: <c>LASER_CAL</c>.</summary>
public enum LaserCalibration { Perfect, Typical, Sloppy }

/// <summary>Line laser module next to the camera. Defaults: the reference's <c>laser*</c> parameters.</summary>
public sealed record LaserParams
{
    public bool Fitted { get; init; } = true;
    /// <summary>Laser to camera distance (to the left) [m].</summary>
    public double Baseline { get; init; } = 0.05;
    /// <summary>Where the toed-in fan crosses the optical axis [m].</summary>
    public double CrossDistance { get; init; } = 0.5;
    public double Fan { get; init; } = 60 * MathUtil.Deg;
    public LaserMode Mode { get; init; } = LaserMode.Svga;
    /// <summary>Yaw per frame while sweeping [rad].</summary>
    public double Step { get; init; } = 0.5 * MathUtil.Deg;
    /// <summary>Swept sector [rad] (2π = all round).</summary>
    public double Sector { get; init; } = 90 * MathUtil.Deg;
    public LaserCalibration Calibration { get; init; } = LaserCalibration.Typical;
    public double Exposure { get; init; } = 0.008;
    public double MaxRange { get; init; } = 2.0;

    public (int Width, int Height, double Fps, double Readout) ModeSpec => Mode switch
    {
        LaserMode.Cif => (400, 300, 12, 0.015),
        LaserMode.Uxga => (1600, 1200, 1.5, 0.066),
        _ => (800, 600, 5, 0.033),
    };

    /// <summary>Sigma of the calibration error: baseline [m], toe-in [rad].</summary>
    public (double Baseline, double Toe) CalibrationSigma => Calibration switch
    {
        LaserCalibration.Perfect => (0, 0),
        LaserCalibration.Sloppy => (0.002, 0.5 * MathUtil.Deg),
        _ => (0.0005, 0.1 * MathUtil.Deg),
    };
}
