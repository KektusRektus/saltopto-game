using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Sensors;

/// <summary>What the laser sweep is doing.</summary>
public enum LaserState { Idle, Settle, Turn, Sweep, Back }

/// <summary>Counts of the last laser frame.</summary>
public readonly record struct LaserStats(int Lit, int Shadow, int Dim, int Rows, double SigmaPx, double Processing);

/// <summary>
/// Structured light: a 1 mW red line laser sits <see cref="LaserParams.Baseline"/> to the left of the ESP32-CAM, its fan
/// vertical and toed in. Each camera row sees the line once; the ESP32 finds the brightest column per row (sub-pixel)
/// and sends only those numbers. A sweep stands the robot still, turns it to the start of the sector, then turns it
/// slowly through the sector taking a line every frame, and turns back. Reference: <c>class LaserLine</c> in core.js
/// (own random stream here: calibration error first, then the per-row noise).
/// </summary>
public sealed class LaserLine
{
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly double _calBaseline, _calToe;
    private double _t0, _yaw0, _from, _to, _acc, _lastYaw;
    private bool _full;

    public LaserLine(LaserParams p, ITerrain terrain, Rng rng)
    {
        Params = p;
        _terrain = terrain;
        _rng = rng;
        // the calibration error is fixed for this unit (drawn once)
        _calBaseline = rng.NextGaussian();
        _calToe = rng.NextGaussian();
    }

    public LaserParams Params { get; set; }
    public LaserState State { get; private set; }
    public int Frames { get; private set; }
    public double LastTime { get; private set; } = -9;
    public double BusyUntil { get; private set; }
    /// <summary>Sweep progress 0..1.</summary>
    public double Progress { get; private set; }
    public double? DoneTime { get; private set; }
    public LaserStats Stats { get; private set; }
    /// <summary>Simulation only: where the line really hit in the last frame.</summary>
    public IReadOnlyList<Vec3> LastHits { get; private set; } = Array.Empty<Vec3>();

    /// <summary>This unit's calibration error: baseline [m], toe-in [rad]. Reference: <c>calErr()</c>.</summary>
    public (double Baseline, double Toe) CalibrationError
    {
        get
        {
            var (b, t) = Params.CalibrationSigma;
            return (b * _calBaseline, t * _calToe);
        }
    }

    public bool Busy => State != LaserState.Idle;

    /// <summary>Starts a sweep; returns its expected duration [s], or null without a laser.</summary>
    public double? Start(double time, Quat estimatedAttitude)
    {
        if (!Params.Fitted) return null;
        _yaw0 = estimatedAttitude.Yaw;
        State = LaserState.Settle;
        _t0 = time;
        Progress = 0;
        DoneTime = null;
        _full = Params.Sector >= 2 * Math.PI - 1e-3;
        _from = _full ? _yaw0 : _yaw0 - Params.Sector / 2;
        _to = _full ? _yaw0 + 2 * Math.PI : _yaw0 + Params.Sector / 2;
        _acc = 0;
        _lastYaw = _yaw0;
        return (_to - _from) / (Params.Step * Params.ModeSpec.Fps);
    }

    public void Stop(HopperInput input)
    {
        State = LaserState.Idle;
        input.YawRate = 0;
    }

    /// <summary>Runs on the robot every firmware tick: drives the yaw and takes frames. Returns a packet when a frame
    /// was taken (it is ready to send after <see cref="LaserStats.Processing"/> + readout).</summary>
    public LaserPacket? Tick(double time, Hopper r, HopperInput input)
    {
        if (State == LaserState.Idle) return null;
        input.Stick = new Vec2(0, 0);
        input.StickWorld = null;
        input.Scan = false;
        input.Jump = false;
        input.SpinContinuous = false;
        var est = r.Firmware.Estimator;
        double yaw = est.Attitude.Yaw, dy = yaw - _lastYaw;
        dy = Math.Atan2(Math.Sin(dy), Math.Cos(dy));
        _acc += dy;
        _lastYaw = yaw;
        double cur = _yaw0 + _acc;
        switch (State)
        {
            case LaserState.Settle: // wait until it stands still on its foot
                input.YawRate = 0;
                if ((r.Phase == Firmware.HopPhase.Locked && r.Contact && est.Gyro.Length < 0.05 && time - _t0 > 0.4) || time - _t0 > 6)
                    State = LaserState.Turn;
                return null;
            case LaserState.Turn: // quickly to the start of the sector
            {
                double e = _from - cur;
                input.YawRate = MathUtil.Clamp(e * 2, -0.8, 0.8);
                if (Math.Abs(e) < 0.4 * MathUtil.Deg)
                {
                    State = LaserState.Sweep;
                    input.YawRate = 0;
                }
                return null;
            }
            case LaserState.Sweep:
            {
                var m = Params.ModeSpec;
                input.YawRate = Params.Step * m.Fps; // one step of yaw per frame
                LaserPacket? pk = null;
                if (time >= BusyUntil && time - LastTime >= 1 / m.Fps) pk = Capture(time, r);
                Progress = MathUtil.Clamp((cur - _from) / (_to - _from), 0, 1);
                if (cur >= _to) State = LaserState.Back;
                return pk;
            }
            default: // back to where it looked before
            {
                double e = _yaw0 + (_full ? 2 * Math.PI : 0) - cur;
                input.YawRate = MathUtil.Clamp(e * 2, -0.8, 0.8);
                if (Math.Abs(e) < 1 * MathUtil.Deg)
                {
                    State = LaserState.Idle;
                    input.YawRate = 0;
                    DoneTime = time;
                }
                return null;
            }
        }
    }

    /// <summary>One frame: where the fan's rays land, seen by the camera row by row. Reference: <c>LaserLine.capture</c>.</summary>
    public LaserPacket Capture(double time, Hopper r, double ambient = 0)
    {
        LaserParams P = Params;
        var (W, H, _, ro) = P.ModeSpec;
        TofParams mount = r.Params.Tof;
        double hfov = r.Params.Camera.HorizontalFov;
        LaserGeometry G = LaserGeometry.Of(mount.Position, mount.Depression, P.Baseline, P.CrossDistance);
        double th = Math.Tan(hfov / 2), tv = th * H / W;
        Mat3 R0 = Mat3.FromQuat(r.Attitude);
        Vec3 wW = R0 * r.AngularVelocity;
        var rows = new float[H];
        Array.Fill(rows, float.NaN);
        var truth = new List<Vec3>();
        int K = (int)MathUtil.JsRound(H * 1.15); // a little more than one fan ray per row
        int lit = 0, shadow = 0, dim = 0;
        double sSum = 0;
        for (int k = 0; k < K; k++)
        {
            double phi = ((k + 0.5) / K - 0.5) * P.Fan;
            Vec3 db = G.D * Math.Cos(phi) + G.Up * Math.Sin(phi);
            // where the beam hits when its row is read (rolling shutter: the row is only known after a first pass)
            double tb = 0;
            RayHit? hit = null;
            Vec3 hp = default, Cw = default;
            Mat3 R = R0;
            for (int it = 0; it < 2; it++)
            {
                Vec3 rot = wW * tb;
                double ang = rot.Length;
                R = ang > 1e-9 ? Mat3.FromQuat(Quat.FromAxisAngle(rot * (1 / ang), ang) * r.Attitude) : R0;
                Vec3 pos = r.Position + r.Velocity * tb;
                Vec3 Lw = pos + R * G.L;
                Cw = pos + R * G.C;
                Vec3 dw = R * db;
                hit = _terrain.RayAll(Lw, dw, P.MaxRange + 0.5, _rng);
                if (hit is not { } h0) break;
                hp = Lw + dw * h0.T;
                Vec3 vb0 = R.TransposeMultiply(hp - Cw);
                double a0 = Vec3.Dot(vb0, G.F);
                if (a0 < 0.05) { hit = null; break; }
                tb = (((-Vec3.Dot(vb0, G.Up) / a0) / tv + 1) / 2 - 0.5) * ro;
            }
            if (hit is not { } hh) continue;
            Vec3 vb = R.TransposeMultiply(hp - Cw);
            double a = Vec3.Dot(vb, G.F), u = ((-Vec3.Dot(vb, G.Ly) / a) / th + 1) / 2, v = ((-Vec3.Dot(vb, G.Up) / a) / tv + 1) / 2;
            if (u < 0 || u >= 1 || v < 0 || v >= 1) continue;
            double dc = vb.Length;
            if (dc > P.MaxRange) continue;
            // the camera must see the spot: anything in between casts a 'laser shadow'
            Vec3 toC = (hp - Cw).Normalized();
            if (_terrain.RayAll(Cw, toC, dc - 0.004, null) is { } oc && oc.T < dc - 0.006) { shadow++; continue; }
            // brightness: line power over its length (~1/d), Lambertian; ambient light on the same surface competes
            double refl = Materials.All[hh.Material].Reflectance * (hh.Leaf ? 0.8 : 1);
            double cosL = Math.Max(0.05, Math.Abs(Vec3.Dot(hh.Normal, R * db))), cosC = Math.Max(0.05, Math.Abs(Vec3.Dot(hh.Normal, toC)));
            double S = refl * cosL / Math.Max(0.1, hh.T), A = ambient * refl, snr = S / (0.01 + A);
            if (snr < 3) { dim++; continue; }
            // sub-pixel centroid noise: photon/read noise, speckle, a line widened by a grazing view, smear while turning
            double smear = r.AngularVelocity.Length * P.Exposure / (hfov / W);
            double sp = (0.12 + 1.2 / snr + 0.08) / Math.Max(0.3, cosC) + 0.05 * smear;
            int row = (int)Math.Floor(v * H);
            if (!float.IsNaN(rows[row])) continue; // one peak per row
            rows[row] = (float)(u * W + _rng.NextGaussian() * sp);
            truth.Add(hp);
            sSum += sp;
            lit++;
        }
        Frames++;
        LastTime = time;
        double tProc = W * H * 6 / 240e6 + W * H * 2 / 40e6; // per-row peak search + reading the frame from PSRAM
        BusyUntil = time + tProc;
        LastHits = truth;
        Stats = new LaserStats(lit, shadow, dim, H, lit > 0 ? sSum / lit : 0, tProc);
        var (cb, ct) = CalibrationError;
        var est = r.Firmware.Estimator;
        return new LaserPacket
        {
            Time = time, Sequence = Frames, Width = W, Height = H, Rows = rows, HorizontalFov = hfov, Readout = ro,
            Geometry = LaserGeometry.Of(mount.Position, mount.Depression, P.Baseline, P.CrossDistance, cb, ct),
            EstimatedPosition = est.Position, EstimatedAttitude = est.Attitude, EstimatedVelocity = est.Velocity, Gyro = est.Gyro,
            ResetCount = r.ResetCount, AppliedCorrection = r.AppliedCorrection,
        };
    }
}
