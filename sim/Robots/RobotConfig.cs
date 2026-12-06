using Saltopto.Sim.Sensors;

namespace Saltopto.Sim.Robots;

/// <summary>
/// The settings an operator may change on a running robot (sent over the radio, applied by
/// <see cref="Hopper.Configure"/>): gait, scan spins, the go-to assist's habits, the dToF and the camera. Everything
/// else in <see cref="HopperParams"/> is the hardware and stays. Reference: the settings panel writes the same
/// <c>sim.P</c> fields while the simulation runs.
/// </summary>
public sealed record RobotConfig
{
    public Gait Gait { get; init; } = Gait.Chain;
    /// <summary>Yaw spin per flight [rad] (0 = off).</summary>
    public double ScanSpin { get; init; }
    /// <summary>Static scan yaw rate [rad/s].</summary>
    public double ScanRate { get; init; }
    public bool AssistFacesTarget { get; init; }
    public bool AdaptiveLean { get; init; } = true;
    public TofParams Tof { get; init; } = new();
    public CameraParams Camera { get; init; } = new();
    public LaserParams Laser { get; init; } = new();

    public static RobotConfig From(HopperParams p) => new()
    {
        Gait = p.Gait, ScanSpin = p.ScanSpin, ScanRate = p.ScanRate, AssistFacesTarget = p.AssistFacesTarget,
        AdaptiveLean = p.AdaptiveLean, Tof = p.Tof, Camera = p.Camera, Laser = p.Laser,
    };

    /// <summary><paramref name="p"/> with these settings.</summary>
    public HopperParams ApplyTo(HopperParams p) => p with
    {
        Gait = Gait, ScanSpin = ScanSpin, ScanRate = ScanRate, AssistFacesTarget = AssistFacesTarget,
        AdaptiveLean = AdaptiveLean, Tof = Tof, Camera = Camera, Laser = Laser,
    };
}
