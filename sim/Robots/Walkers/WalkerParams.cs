using Saltopto.Sim.Numerics;
using Saltopto.Sim.Sensors;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// The walker as a whole unit: the quadruped body plus the same electronics the hopper carries (ESP32, 6-axis IMU,
/// dToF, camera, strobe), a bigger battery and the leg servos' power. The dToF and camera sit on the body's nose.
/// </summary>
public sealed record WalkerParams
{
    public QuadrupedParams Body { get; init; } = new();

    /// <summary>The hopper's electronics, reused part for part: IMU noise and biases, ESP32 and camera power, strobe.
    /// Its dToF mount is replaced by <see cref="Tof"/>.</summary>
    public HopperParams Electronics { get; init; } = new();

    /// <summary>dToF on the nose (front face, 2 cm above the body's middle), tilted 15° down.</summary>
    public TofParams Tof { get; init; } = new() { Position = new Vec3(0.15, 0, 0.02) };

    /// <summary>Two-axis rotating lidar on top of the nose.</summary>
    public LidarParams Lidar { get; init; } = new();

    /// <summary>The jerry-rigged shotgun on its back; null = none fitted.</summary>
    public ShotgunParams? Shotgun { get; init; } = new();

    /// <summary>Stills while it walks (it never flies): the blur limit decides.</summary>
    public CameraParams Camera { get; init; } = new() { When = CameraWhen.Stance, SpinPause = false };

    /// <summary>Battery pack, as an equivalent single cell [Ah] and its internal resistance [ohm].</summary>
    public double CapacityAh { get; init; } = 1.5;
    public double InternalResistance { get; init; } = 0.05;

    /// <summary>Twelve servos holding the stance [W].</summary>
    public double PowerLegsHold { get; init; } = 1.5;
    /// <summary>Extra servo power at the trot's top speed [W] (scales with speed).</summary>
    public double PowerLegsWalk { get; init; } = 5.0;
    /// <summary>Servo power while it struggles back up after a fall [W].</summary>
    public double PowerLegsRecover { get; init; } = 6.0;

    /// <summary>Joint encoders: noise of a foot position worked out from the joint angles [m].</summary>
    public double EncoderNoise { get; init; } = 0.0005;
    /// <summary>Leg odometry runs at this period [s] (foot displacement over the period gives the body velocity).</summary>
    public double LegOdometryPeriod { get; init; } = 0.01;
    /// <summary>What the filter assumes for one leg-odometry velocity (slip, compliance, encoder noise) [m/s].</summary>
    public double LegVelocitySigma { get; init; } = 0.05;
    /// <summary>Walking drift the filter allows for: position [m/√m] and heading [rad/√m] uncertainty after one metre
    /// (grows with the square root of the distance). Sets how much a SLAM correction is believed.</summary>
    public double OdometryDrift { get; init; } = 0.05;
    public double OdometryYawDrift { get; init; } = 1.0 * MathUtil.Deg;
    /// <summary>What the filter assumes for the base station's scan-matched pose: position [m] and heading [rad].</summary>
    public double SlamPositionSigma { get; init; } = 0.03;
    public double SlamYawSigma { get; init; } = 1.0 * MathUtil.Deg;

}
