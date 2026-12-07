using Saltopto.Sim.Sensors;

namespace Saltopto.Sim.Robots;

/// <summary>The LED next to the camera lens, as its own module: when it lights and how bright.</summary>
public sealed record LedParams
{
    public CameraLed Mode { get; init; } = CameraLed.Auto;
    /// <summary>Irradiance of a surface 1 m away, facing it (scene units, 1 = daylight). Power and how far a creature
    /// sees it scale with it.</summary>
    public double Brightness { get; init; } = Default;
    public const double Default = 0.9;

    /// <summary>Power while lit, for an LED that draws <paramref name="nominal"/> [W] at the default brightness.</summary>
    public double Power(double nominal) => nominal * (Brightness / Default);
    /// <summary>How far a creature notices the flash of a still [m].</summary>
    public double SeenRange => 10 * System.Math.Sqrt(Brightness / Default);

    public static LedParams Of(CameraParams c) => new() { Mode = c.Led, Brightness = c.LedK };
    public CameraParams Into(CameraParams c) => c with { Led = Mode, LedK = Brightness };
}

/// <summary>The hopper's drive (its leg and props' firmware): gait, spins, the go-to assist's habits.</summary>
public sealed record HopDrive
{
    public Gait Gait { get; init; } = Gait.Chain;
    public double ScanSpin { get; init; }
    public double ScanRate { get; init; }
    public bool AssistFacesTarget { get; init; }
    public bool AdaptiveLean { get; init; } = true;
}

/// <summary>
/// The operator's settings of every module a unit carries, one record per module; null = that module is not fitted.
/// The terminal stages them per module and uploads one module at a time (a command over the radio each); the unit
/// applies what arrives with <see cref="IRobot.Configure"/>. The camera's LED is its own module (it sits on the camera
/// board, so the camera sensor reads it from there).
/// </summary>
public sealed record ModuleSettings
{
    public HopDrive? Hop { get; init; }
    public TofParams? Tof { get; init; }
    public CameraParams? Camera { get; init; }
    public LedParams? Led { get; init; }
    public LaserParams? Laser { get; init; }
    public LidarParams? Lidar { get; init; }
}
