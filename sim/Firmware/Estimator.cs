using System;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Firmware;

/// <summary>
/// On-board state estimate: attitude from the gyro with a Mahony accelerometer correction while standing; position and
/// velocity from leg kinematics in stance and from integrating the accelerometer in flight.
/// Estimator half of <c>class Estimator</c> in reference/core.js (the sensor half is <see cref="Imu"/>).
/// </summary>
public sealed class Estimator
{
    private readonly HopperParams _p;
    private Vec3 _biasHat;
    private Vec3? _foot;
    private bool _prevContact = true;
    private double? _sPrev;
    private double _still;

    /// <param name="start">Pose the robot was placed at (the estimate restarts from it).</param>
    /// <param name="gyroCalibration">Gyro bias measured on the bench.</param>
    public Estimator(HopperParams p, Vec3 startPosition, Quat startAttitude, Vec3 gyroCalibration)
    {
        _p = p;
        Attitude = startAttitude;
        Position = startPosition;
        _biasHat = gyroCalibration;
        LastFootZ = startPosition.Z - p.LegExtended;
    }

    public Quat Attitude { get; private set; }
    public Vec3 Position { get; private set; }
    public Vec3 Velocity { get; private set; }
    /// <summary>Gyro reading of the last update (bias not removed), as the controller uses it.</summary>
    public Vec3 Gyro { get; private set; }
    /// <summary>Height of the foot at the last touchdown [m].</summary>
    public double LastFootZ { get; private set; }
    /// <summary>In stance: the pinned foot relative to <see cref="Position"/> [m]; null in flight.</summary>
    public Vec3? StanceFoot => _foot is { } f ? f - Position : null;
    /// <summary>Accelerometer clipped readings so far, and whether it happened in this hop.</summary>
    public int ClipCount { get; private set; }
    public bool ClippedThisHop { get; private set; }

    /// <summary>Moves the estimate into the base station's corrected map frame: D(x) = Rz(dth)(x - tOld) + tNew.
    /// Reference: the estimator part of <c>Robot.applyCorrection</c>.</summary>
    internal void ApplyCorrection(Protocol.MapCorrection from, Protocol.MapCorrection to)
    {
        double dth = to.Theta - from.Theta, c = Math.Cos(dth), sn = Math.Sin(dth);
        Vec3 D(Vec3 p)
        {
            Vec3 d = p - from.Translation;
            return new Vec3(c * d.X - sn * d.Y + to.Translation.X, sn * d.X + c * d.Y + to.Translation.Y, d.Z + to.Translation.Z);
        }
        double dz = to.Translation.Z - from.Translation.Z;
        Position = D(Position);
        if (_foot is { } f) _foot = D(f);
        Velocity = new Vec3(c * Velocity.X - sn * Velocity.Y, sn * Velocity.X + c * Velocity.Y, Velocity.Z);
        Attitude = Quat.FromAxisAngle(Vec3.UnitZ, dth) * Attitude;
        LastFootZ += dz;
    }

    /// <param name="dt">Estimator period [s].</param>
    /// <param name="io">Sensor readings (the IMU was sampled just before).</param>
    /// <param name="thrustCommandSum">Sum of the commanded prop thrusts [N] (the firmware's own output).</param>
    public void Update(double dt, IHopperSensors io, double thrustCommandSum)
    {
        Vec3 gyro = io.Gyro, acc = io.Acc;
        if (io.AccClipped)
        {
            ClipCount++;
            ClippedThisHop = true;
        }
        Gyro = gyro;

        // Attitude: gyro, plus a Mahony accelerometer correction while standing still on the foot.
        Vec3 wc = gyro - _biasHat;
        double an = acc.Length;
        if (io.Contact && io.RatchetEngaged && an > 0.85 * _p.G && an < 1.15 * _p.G)
        {
            Mat3 rh0 = Mat3.FromQuat(Attitude);
            var vEst = new Vec3(rh0.M20, rh0.M21, rh0.M22); // world up expressed in body
            Vec3 vMeas = acc * (1 / an);
            Vec3 e = Vec3.Cross(vMeas, vEst);
            wc = wc + e * _p.MahonyKp;
            // Mahony integral: learn the gyro bias while standing (roll/pitch observable via gravity).
            if (_p.MahonyKi != 0)
                _biasHat = new(_biasHat.X - _p.MahonyKi * e.X * dt, _biasHat.Y - _p.MahonyKi * e.Y * dt, _biasHat.Z - _p.MahonyKi * e.Z * dt);
        }

        Attitude = Attitude.Integrate(wc, dt);
        Mat3 rh = Mat3.FromQuat(Attitude);
        double s = _p.LegExtended - MathUtil.JsRound(io.LegCompression / 2e-5) * 2e-5; // leg encoder: 0.02 mm
        double sd = _sPrev is { } sp ? (s - sp) / dt : 0;
        _sPrev = s;
        var rfB = new Vec3(_p.LegOffset, 0, -s);
        bool footSw = io.FootSwitch;
        if (footSw)
        {
            if (!_prevContact || _foot is null)
            {
                _foot = Position + rh * rfB;
                LastFootZ = _foot.Value.Z;
                ClippedThisHop = false;
            }
            // Stance kinematics: foot pinned, COM = foot - R rf, velocity from gyro and leg encoder rate.
            Position = _foot.Value - rh * rfB;
            Vec3 rCom = rfB * -1;
            Velocity = rh * (Vec3.Cross(gyro, rCom) + new Vec3(0, 0, sd));
        }
        else
        {
            // Lift-off: the leg end stop shares the body's momentum with the foot mass.
            if (_prevContact && _foot is not null) Velocity = Velocity * _p.LiftoffK;
            _foot = null;
            Vec3 aw = rh * acc + new Vec3(0, 0, -_p.G);
            // Zero-velocity update when lying still (not while the props carry the weight).
            bool lift = thrustCommandSum > 0.3 * (_p.BodyMass + _p.FootMass) * _p.G;
            if (!lift && Math.Abs(an - _p.G) < 0.6 && gyro.Length < 0.15) _still += dt; else _still = 0;
            Velocity = _still > 0.15 ? Vec3.Zero : Velocity + aw * dt;
            Position = Position + Velocity * dt;
        }
        _prevContact = footSw;
    }
}
