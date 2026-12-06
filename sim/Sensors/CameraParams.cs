using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>OV2640 output size: QQVGA 160x120 (fast) or QVGA 320x240.</summary>
public enum CameraResolution { Qqvga, Qvga }

/// <summary>The white LED next to the lens: always, never, or only when it is dark.</summary>
public enum CameraLed { Auto, On, Off }

/// <summary>When the ESP32 takes a still: at the top of a hop, only while standing, or both.</summary>
public enum CameraWhen { Both, Apex, Stance }

/// <summary>
/// ESP32-CAM (OV2640) setup. It sits with the dToF and looks the same way (<see cref="TofParams.Position"/> and
/// <see cref="TofParams.Depression"/>). Reference: <c>camMode, camRes, camHfov, camLed, camLedK, camMaxGain,
/// camPeriod, camGX, camWhen, camMaxExp, camReadout, camMaxBlur, camSpinPause, camCycPx</c>.
/// </summary>
public sealed record CameraParams
{
    public CameraResolution Resolution { get; init; } = CameraResolution.Qqvga;
    /// <summary>Horizontal field of view [rad].</summary>
    public double HorizontalFov { get; init; } = 62 * MathUtil.Deg;
    public CameraLed Led { get; init; } = CameraLed.Auto;
    /// <summary>LED brightness: irradiance of a surface 1 m away, facing it (scene units, 1 = daylight).</summary>
    public double LedK { get; init; } = 0.9;
    /// <summary>Highest analog gain.</summary>
    public double MaxGain { get; init; } = 16;
    /// <summary>Time between stills [s].</summary>
    public double Period { get; init; } = 1.0;
    /// <summary>Feature tiles across the picture (rows: 3/4 of that).</summary>
    public int TilesX { get; init; } = 20;
    public CameraWhen When { get; init; } = CameraWhen.Both;
    /// <summary>Longest exposure [s].</summary>
    public double MaxExposure { get; init; } = 0.03;
    /// <summary>Rolling shutter: time to read out all rows [s].</summary>
    public double Readout { get; init; } = 0.03;
    /// <summary>A still is skipped while the expected motion blur is above this [px].</summary>
    public double MaxBlur { get; init; } = 2.5;
    /// <summary>The scan spin pauses near the apex when a still is due.</summary>
    public bool SpinPause { get; init; } = true;
    /// <summary>ESP32 cycles per pixel for the on-board tile features.</summary>
    public double CyclesPerPixel { get; init; } = 60;
    /// <summary>Ambient light 0..1 (0 = a dark bunker, only the LED lights the scene; 1 = sun). Reference:
    /// <c>ambientOf(P, ter)</c>, which is 0 in the bunker.</summary>
    public double Ambient { get; init; } = 0;

    public int Width => Resolution == CameraResolution.Qvga ? 320 : 160;
    public int Height => Resolution == CameraResolution.Qvga ? 240 : 120;
}
