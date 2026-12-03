using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>
/// 6-axis IMU on the body: gyro and accelerometer with constant bias, bias random walk, white noise and clipping.
/// Sensor model half of <c>Estimator</c> in reference/core.js (the estimator half is in Saltopto.Sim.Firmware).
/// Reads the truth; firmware only ever sees <see cref="Gyro"/> and <see cref="Acc"/>.
/// </summary>
public sealed class Imu
{
    private const double GyroRange = 2000 * MathUtil.Deg;

    private readonly HopperParams _p;
    private readonly Rng _rng;
    private Vec3 _gyroBias;
    private readonly Vec3 _accBias;

    /// <summary>Draws the sensor's biases (6 normal samples). Reference: <c>new Estimator(robot, hard)</c>.</summary>
    public Imu(HopperParams p, Rng rng)
    {
        _p = p;
        _rng = rng;
        _gyroBias = new(rng.NextGaussian() * p.GyroBias, rng.NextGaussian() * p.GyroBias, rng.NextGaussian() * p.GyroBias);
        _accBias = new(rng.NextGaussian() * p.AccBias, rng.NextGaussian() * p.AccBias, rng.NextGaussian() * p.AccBias);
    }

    /// <summary>Latest angular rate reading, body frame [rad/s].</summary>
    public Vec3 Gyro { get; private set; }
    /// <summary>Latest specific force reading, body frame [m/s^2] (reads +g up when at rest).</summary>
    public Vec3 Acc { get; private set; } = new(0, 0, 9.81);
    /// <summary>The last reading hit the accelerometer's range.</summary>
    public bool Clipped { get; private set; }

    /// <summary>
    /// Bench calibration before arming: the robot lies still, the gyro bias is measured with ~0.03 deg/s error.
    /// Returns the bias estimate (3 normal samples), or zero when calibration is off.
    /// </summary>
    public Vec3 CalibrateGyro() => _p.GyroCalibration
        ? new(_gyroBias.X + _rng.NextGaussian() * 0.03 * MathUtil.Deg,
              _gyroBias.Y + _rng.NextGaussian() * 0.03 * MathUtil.Deg,
              _gyroBias.Z + _rng.NextGaussian() * 0.03 * MathUtil.Deg)
        : Vec3.Zero;

    /// <summary>Takes one reading of the true body rate, attitude and acceleration (world, without gravity).</summary>
    public void Sample(Vec3 omegaBody, Quat attitude, Vec3 accelWorld)
    {
        _gyroBias = new(_gyroBias.X + _rng.NextGaussian() * 2e-6, _gyroBias.Y + _rng.NextGaussian() * 2e-6, _gyroBias.Z + _rng.NextGaussian() * 2e-6);
        double gx = MathUtil.Clamp(omegaBody.X + _gyroBias.X + _rng.NextGaussian() * _p.GyroNoise, -GyroRange, GyroRange);
        double gy = MathUtil.Clamp(omegaBody.Y + _gyroBias.Y + _rng.NextGaussian() * _p.GyroNoise, -GyroRange, GyroRange);
        double gz = MathUtil.Clamp(omegaBody.Z + _gyroBias.Z + _rng.NextGaussian() * _p.GyroNoise, -GyroRange, GyroRange);
        Gyro = new(gx, gy, gz);

        Vec3 fb = Mat3.FromQuat(attitude).TransposeMultiply(accelWorld - new Vec3(0, 0, -_p.G));
        double ax = fb.X + _accBias.X + _rng.NextGaussian() * _p.AccNoise;
        double ay = fb.Y + _accBias.Y + _rng.NextGaussian() * _p.AccNoise;
        double az = fb.Z + _accBias.Z + _rng.NextGaussian() * _p.AccNoise;
        Clipped = false;
        Acc = new(Clip(ax), Clip(ay), Clip(az));
    }

    private double Clip(double a)
    {
        if (Math.Abs(a) > _p.AccClip)
        {
            Clipped = true;
            return MathUtil.JsSign(a) * _p.AccClip;
        }
        return a;
    }
}
