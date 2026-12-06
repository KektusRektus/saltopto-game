using System;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Firmware;

/// <summary>Pilot automation state. Reference: <c>robot.seq</c>.</summary>
public enum HopSequence
{
    Idle,
    /// <summary>Winding the spring.</summary>
    Wind,
    /// <summary>Wound; waiting for the lean to settle.</summary>
    Wait,
    /// <summary>Winch drives the cam to release.</summary>
    Fire,
    /// <summary>In flight, wanting to hop again.</summary>
    Air,
}

/// <summary>
/// The hopper's on-board software: estimator, pilot automation (wind, wait, fire) and attitude/yaw controller with
/// control allocation to the four props. Reference: <c>Robot.pilot</c>, <c>Robot.control</c> and the firmware parts
/// of <c>Robot.step</c> in reference/core.js. Reads only <see cref="IHopperSensors"/>.
/// </summary>
public sealed class HopperFirmware
{
    private HopperParams _p;

    /// <summary>The robot's parameters; the operator's settings may change while it runs (<see cref="Robots.Hopper.Configure"/>).</summary>
    internal HopperParams Params { get => _p; set => _p = value; }
    private readonly PropRing _props;
    private readonly IHopperSensors _io;

    // pilot
    private double _seqT;
    // controller
    private double _leanRefX, _leanRefY, _leanVX, _leanVY;
    private double _integX, _integY;
    private double _settleT;
    private double? _yawRef;
    private double? _idleNow;
    private bool _brake;
    private double? _launchVz;
    private double? _tdT;
    private double? _tsEst;
    private double? _capEta;
    private double _tdKE, _tdE0;
    private Vec3? _launchEst;
    private double _launchLean;
    private Spin? _spin;
    private readonly double[] _tcmd = new double[4];

    private sealed class Spin
    {
        public double Yaw0, Amount, T, Unwrap;
    }

    /// <summary>A map correction from the base station: the estimate moves into the corrected frame, and so do the
    /// yaw reference and a running scan spin. Reference: <c>Robot.applyCorrection</c>.</summary>
    internal void ApplyCorrection(Protocol.MapCorrection from, Protocol.MapCorrection to)
    {
        double dth = to.Theta - from.Theta;
        Estimator.ApplyCorrection(from, to);
        if (_yawRef is not null) _yawRef += dth;
        if (_spin is { } sp)
        {
            sp.Yaw0 += dth;
            sp.Unwrap += dth;
        }
    }

    public HopperFirmware(HopperParams p, PropRing props, IHopperSensors io, Estimator estimator)
    {
        _p = p;
        _props = props;
        _io = io;
        Estimator = estimator;
    }

    public Estimator Estimator { get; }
    public HopSequence Sequence { get; private set; } = HopSequence.Idle;
    /// <summary>Winch motor on.</summary>
    public bool Winch { get; private set; }
    /// <summary>Pogo gait: ratchet position to pre-wind to in flight [m], or null.</summary>
    public double? AirTarget { get; private set; }
    /// <summary>Hopping without a pause (stick held, or scanning).</summary>
    public bool Chaining { get; private set; }
    /// <summary>Attitude error [rad], torque request [N m], allocation saturated, last step.</summary>
    public double AttitudeError { get; private set; }
    public Vec3 TorqueCommand { get; private set; }
    public bool Saturated { get; private set; }
    /// <summary>Tilt (body up, world x/y) at the moment of release.</summary>
    public Vec2 LaunchTilt { get; private set; }
    /// <summary>Learned hop length per unit sin(lean): last hop distance, lean and count.</summary>
    public (double Distance, double Lean, int Count)? HopEstimate { get; private set; }
    /// <summary>Commanded thrust per prop [N].</summary>
    public ReadOnlySpan<double> ThrustCommand => _tcmd;

    /// <summary>Restart after the robot was (re)placed.</summary>
    public void Reset()
    {
        _leanRefX = _leanRefY = _leanVX = _leanVY = 0;
        _integX = _integY = 0;
        LaunchTilt = default;
        Sequence = HopSequence.Idle;
        _yawRef = null;
        _spin = null;
        Winch = false;
        for (int i = 0; i < 4; i++) _tcmd[i] = _p.ThrustIdle;
    }

    // ---------------------------------------------------------------------------------------------- pilot automation

    /// <summary>Reference: <c>Robot.pilot(dt, input)</c>.</summary>
    public void Pilot(double dt, HopperInput input)
    {
        Vec2 stick = input.Stick;
        bool moving = MathUtil.Hypot(stick.X, stick.Y) > 0.12;
        bool want = input.Jump || moving || input.Scan;
        Chaining = _p.Gait != Gait.Stop && (moving || input.Scan);
        // manual winch
        if (input.Winch)
        {
            Winch = _io.RatchetEngaged;
            Sequence = HopSequence.Idle;
            AirTarget = null;
            return;
        }
        if (_io.Phase == HopPhase.Flight)
        {
            Sequence = want ? HopSequence.Air : HopSequence.Idle;
            // Salto-style pre-wind: wind so that the expected landing energy just fills the spring.
            if (want && _p.Gait == Gait.Pogo && _io.RatchetEngaged)
            {
                Estimator e = Estimator;
                double m = _p.BodyMass + _p.FootMass;
                double dz = Math.Max(0, e.Position.Z - (e.LastFootZ + _p.LegExtended));
                double vzTd2 = e.Velocity.Z * e.Velocity.Z + 2 * _p.G * dz;
                double keTd = 0.5 * m * (e.Velocity.X * e.Velocity.X + e.Velocity.Y * e.Velocity.Y + vzTd2);
                double eCap = (_capEta is { } ce && ce != 0 ? ce : 0.7) * keTd;
                double eTgt = HopperLeg.SpringEnergy(_p, _p.Stroke) - eCap;
                double lo = 0, hi = _p.Stroke;
                for (int i = 0; i < 24; i++)
                {
                    double mid = (lo + hi) / 2;
                    if (HopperLeg.SpringEnergy(_p, mid) < eTgt) lo = mid; else hi = mid;
                }
                AirTarget = Math.Max(0, lo - 0.002);
                Winch = _io.RatchetPosition < AirTarget;
            }
            else
            {
                Winch = false;
                AirTarget = null;
            }
            return;
        }
        AirTarget = null;
        if (!want)
        {
            Sequence = Sequence == HopSequence.Fire ? HopSequence.Fire : HopSequence.Idle;
            if (Sequence == HopSequence.Idle) Winch = false;
        }
        if (want && (Sequence is HopSequence.Idle or HopSequence.Air) && _io.RatchetEngaged
            && (_io.Phase is HopPhase.Locked or HopPhase.Compress))
            Sequence = HopSequence.Wind;

        switch (Sequence)
        {
            case HopSequence.Wind:
                Winch = true;
                if (_io.RatchetPosition >= _p.Stroke - _p.PreStop)
                {
                    Winch = false;
                    Sequence = HopSequence.Wait;
                    _seqT = 0;
                }
                break;
            case HopSequence.Wait:
            {
                Winch = false;
                _seqT += dt;
                Estimator e = Estimator;
                Mat3 r = Mat3.FromQuat(e.Attitude);
                double err = MathUtil.Hypot(r.M02 - _leanRefX, r.M12 - _leanRefY);
                double smag = Math.Min(1, MathUtil.Hypot(stick.X, stick.Y));
                double leanTarget = Math.Sin(input.LeanAuto ?? input.Lean) * smag;
                bool refDone = Math.Abs(MathUtil.Hypot(_leanRefX, _leanRefY) - leanTarget) < 0.01;
                double tol = Chaining ? 2.5 * _p.ReleaseTolerance : _p.ReleaseTolerance;
                if (refDone && err < Math.Sin(tol)
                    && MathUtil.Hypot(e.Gyro.X, e.Gyro.Y) < (Chaining ? 2 : 1) * _p.ReleaseRateTolerance
                    && _seqT > (Chaining ? 0.02 : 0.1))
                    Sequence = HopSequence.Fire;
                if (!want) Sequence = HopSequence.Idle;
                break;
            }
            case HopSequence.Fire:
                Winch = true;
                break;
            default:
                Winch = false;
                break;
        }
    }

    // ---------------------------------------------------------------------------------------------------- controller

    /// <summary>Attitude and yaw control, then allocation to the props. Reference: <c>Robot.control(dt, input, V)</c>.</summary>
    public void Control(double dt, HopperInput input, double voltage)
    {
        Estimator est = Estimator;
        Quat qh = est.Attitude;
        Mat3 rh = Mat3.FromQuat(qh);
        var uh = new Vec3(rh.M02, rh.M12, rh.M22); // estimated body up (world)
        double yaw = qh.Yaw;
        Vec3 gyro = est.Gyro;
        bool inContact = _io.Contact;
        HopPhase phase = _io.Phase;
        Vec2 stick = input.Stick;
        double smag = Math.Min(1, MathUtil.Hypot(stick.X, stick.Y));
        double tiltX = 0, tiltY = 0; // world-frame horizontal tilt (sin components)

        if (inContact)
        {
            // Settle after a landing before taking the pilot's lean (skipped when chaining hops).
            if (phase == HopPhase.Locked && MathUtil.Hypot(gyro.X, gyro.Y) < 1.0) _settleT += dt;
            else if (phase != HopPhase.Push) _settleT = 0;
            bool settled = _settleT > 0.25 || phase == HopPhase.Push || (_p.Gait != Gait.Stop && Chaining);
            double tx = 0, ty = 0;
            if (settled && smag > 0)
            {
                double sl = Math.Sin(input.LeanAuto ?? input.Lean) * smag, fx = stick.X / smag, fy = stick.Y / smag;
                tx = (fx * Math.Cos(yaw) - fy * Math.Sin(yaw)) * sl;
                ty = (fx * Math.Sin(yaw) + fy * Math.Cos(yaw)) * sl;
            }
            // Second-order shaped lean reference (rate and acceleration limited): no step kicks.
            ShapeLean(tx, ref _leanRefX, ref _leanVX, dt);
            ShapeLean(ty, ref _leanRefY, ref _leanVY, dt);
            tiltX = _leanRefX;
            tiltY = _leanRefY;
        }
        else
        {
            if (!_brake && (_launchVz ?? 1) < 0.8)
            {
                // A few-cm bounce after a landing is not a hop: stay upright instead of aiming the leg.
            }
            else if (_p.Gait == Gait.Pogo && Chaining)
            {
                // Raibert foot placement: foot ahead by v Ts / 2, plus a speed correction towards the stick.
                Vec3 vh = est.Velocity;
                double vmax = _p.PogoVMax * smag, fx = smag != 0 ? stick.X / smag : 0, fy = smag != 0 ? stick.Y / smag : 0;
                double vdx = (fx * Math.Cos(yaw) - fy * Math.Sin(yaw)) * vmax, vdy = (fx * Math.Sin(yaw) + fy * Math.Cos(yaw)) * vmax;
                double ts = _tsEst ?? 0.045, l = _p.LegExtended;
                double xfx = vh.X * ts / 2 + _p.PogoK * (vh.X - vdx), xfy = vh.Y * ts / 2 + _p.PogoK * (vh.Y - vdy);
                double m = MathUtil.Hypot(xfx, xfy), mx = Math.Sin(_p.TouchdownMaxTilt) * l;
                if (m > mx)
                {
                    xfx = xfx * mx / m;
                    xfy = xfy * mx / m;
                }
                tiltX = -xfx / l;
                tiltY = -xfy / l;
            }
            else if (_p.LandMode == LandMode.Mirror)
            {
                tiltX = -_p.MirrorK * LaunchTilt.X;
                tiltY = -_p.MirrorK * LaunchTilt.Y;
            }
            else
            {
                Vec3 vh = est.Velocity;
                double dz = Math.Max(0, est.Position.Z - (est.LastFootZ + _p.LegExtended));
                double vzTd = -Math.Sqrt(vh.Z * vh.Z + 2 * _p.G * dz);
                Vec3 leg = new Vec3(-vh.X, -vh.Y, -Math.Min(vzTd, -0.3)).Normalized(); // leg along velocity: up = -v
                double ang = Math.Acos(MathUtil.Clamp(leg.Z, -1, 1)) * _p.TouchdownAlign;
                ang = Math.Min(ang, _p.TouchdownMaxTilt);
                double hz = MathUtil.OrOne(MathUtil.Hypot(leg.X, leg.Y));
                tiltX = leg.X / hz * Math.Sin(ang);
                tiltY = leg.Y / hz * Math.Sin(ang);
            }
            _leanRefX = tiltX;
            _leanRefY = tiltY;
            _leanVX = _leanVY = 0;
        }

        var ud = new Vec3(tiltX, tiltY, Math.Sqrt(Math.Max(0, 1 - tiltX * tiltX - tiltY * tiltY)));
        Vec3 ew = Vec3.Cross(uh, ud);
        Vec3 eb = rh.TransposeMultiply(ew);
        AttitudeError = Math.Asin(Math.Min(1, ew.Length));
        double tau0, tau1;
        double s = _p.LegExtended - _io.LegCompression;
        Vec3 inertia = _p.Inertia;
        if (inContact)
        {
            double ip = inertia.X + _p.BodyMass * s * s;
            double wn = _p.StanceWn, z = _p.StanceZeta;
            _integX = MathUtil.Clamp(_integX + eb.X * dt, -0.05, 0.05);
            _integY = MathUtil.Clamp(_integY + eb.Y * dt, -0.05, 0.05);
            // PD on the deviation from the reference, plus a small integral for build offsets.
            tau0 = ip * (wn * wn * eb.X - 2 * z * wn * gyro.X + _p.StanceKi * wn * wn * _integX);
            tau1 = ip * (wn * wn * eb.Y - 2 * z * wn * gyro.Y + _p.StanceKi * wn * wn * _integY);
            if (_p.GravityFeedForward)
            {
                // Gravity torque about the foot at the current tilt: zero when upright.
                Vec3 rCom = rh * new Vec3(-_p.LegOffset, 0, s); // foot -> COM (world)
                Vec3 tg = Vec3.Cross(rCom, new Vec3(0, 0, -_p.BodyMass * _p.G));
                Vec3 tb = rh.TransposeMultiply(tg);
                tau0 -= tb.X;
                tau1 -= tb.Y;
            }
        }
        else
        {
            _integX = _integY = 0;
            double wn = _p.FlightWn, z = _p.FlightZeta;
            tau0 = inertia.X * (wn * wn * eb.X - 2 * z * wn * gyro.X);
            tau1 = inertia.Y * (wn * wn * eb.Y - 2 * z * wn * gyro.Y);
        }

        // Yaw: heading hold (the pilot turns the reference); in flight optionally a scan spin.
        _yawRef ??= yaw;
        const double coll = 0; // collective thrust: only the (not ported) shuttle airframe uses it
        if (inContact) _brake = false;
        // The scan spin pauses around the apex when a photo is due (a spinning camera smears the picture).
        bool spinning = input.Scan || input.SpinContinuous;
        bool pauseSpin = spinning && input.CameraDue && !inContact && Math.Abs(est.Velocity.Z) < 1.2;
        double scanYaw = spinning && !pauseSpin ? _p.ScanRate : 0;
        _yawRef += (input.YawRate + scanYaw) * dt;
        double ey = _yawRef.Value - yaw;
        ey = Math.Atan2(Math.Sin(ey), Math.Cos(ey));
        double yawRateCmd = input.YawRate + scanYaw + 6 * ey;
        if (!inContact && _spin is { } sp)
        {
            double tt = MathUtil.Clamp(_io.FlightTime / sp.T, 0, 1);
            double sm = tt * tt * (3 - 2 * tt), dsm = 6 * tt * (1 - tt) / sp.T;
            sp.Unwrap += gyro.Z * dt;
            double eS = (sp.Yaw0 + sp.Amount * sm) - sp.Unwrap;
            yawRateCmd = sp.Amount * dsm + 10 * eS;
        }
        double tau2 = inertia.Z * _p.YawKp * (yawRateCmd - gyro.Z) * (inContact ? 1.5 : 1);
        TorqueCommand = new Vec3(tau0, tau1, tau2);

        // Allocation: about the COM in flight, about the foot on the ground.
        Vec3 r0 = inContact ? new Vec3(_p.LegOffset, 0, -s) : Vec3.Zero;
        var (b, pinv) = _props.Allocation(r0);
        double tmax = _props.MaxThrust(voltage);
        Span<double> tc = stackalloc double[3];
        for (int k = 0; k < 3; k++)
        {
            double a = 0;
            for (int j = 0; j < 4; j++) a = a + b[k, j] * coll;
            tc[k] = a;
        }
        Span<double> dRP = stackalloc double[4], dY = stackalloc double[4], d = stackalloc double[4];
        Dev(pinv, tau0 - tc[0], tau1 - tc[1], 0, dRP);
        Dev(pinv, 0, 0, tau2 - tc[2], dY);
        for (int i = 0; i < 4; i++) d[i] = dRP[i] + dY[i];
        Saturated = false;
        if (Spread(d) > tmax)
        {
            Saturated = true;
            double kY = Math.Max(0, Math.Min(1, (tmax - Spread(dRP)) / Math.Max(1e-9, Spread(d) - Spread(dRP))));
            for (int i = 0; i < 4; i++) d[i] = dRP[i] + kY * dY[i];
            if (Spread(d) > tmax)
            {
                double k = tmax / Spread(d);
                for (int i = 0; i < 4; i++) d[i] = d[i] * k;
            }
        }
        // Adaptive idle: lower idle thrust when standing calm (props spin slower = less power).
        bool calm = inContact && phase == HopPhase.Locked && AttitudeError < 2.5 * MathUtil.Deg
                    && MathUtil.Hypot(gyro.X, gyro.Y) < 0.35 && Sequence != HopSequence.Fire;
        double idleTgt = _p.AdaptiveIdle && calm ? _p.ThrustIdleLow : _p.ThrustIdle;
        _idleNow = _idleNow is not { } idle
            ? _p.ThrustIdle
            : idle + (idleTgt - idle) * Math.Min(1, dt / (idleTgt < idle ? 0.3 : 0.02));
        double baseT = Math.Max(_idleNow.Value, coll);
        for (int i = 0; i < 4; i++) _tcmd[i] = baseT + d[i];
        double mn = Min(_tcmd), mxT = Max(_tcmd);
        if (mn < 0) for (int i = 0; i < 4; i++) _tcmd[i] = _tcmd[i] - mn;
        else if (mxT > tmax) for (int i = 0; i < 4; i++) _tcmd[i] = _tcmd[i] - (mxT - tmax);
        for (int i = 0; i < 4; i++) _tcmd[i] = MathUtil.Clamp(_tcmd[i], 0, tmax);
        if (!_io.Armed) Array.Clear(_tcmd);
        _props.SetCommand(_tcmd);
    }

    private void ShapeLean(double target, ref double leanRef, ref double leanV, double dt)
    {
        double e = target - leanRef;
        double vWant = MathUtil.Clamp(MathUtil.JsSign(e) * Math.Sqrt(2 * _p.LeanAcc * Math.Abs(e)) * 0.9, -_p.LeanRate, _p.LeanRate);
        leanV += MathUtil.Clamp(vWant - leanV, -_p.LeanAcc * dt, _p.LeanAcc * dt);
        leanRef += leanV * dt;
    }

    private static void Dev(double[,] pinv, double t0, double t1, double t2, Span<double> outD)
    {
        for (int k = 0; k < 4; k++) outD[k] = pinv[k, 0] * t0 + pinv[k, 1] * t1 + pinv[k, 2] * t2;
    }

    private static double Max(ReadOnlySpan<double> d)
    {
        double m = double.NegativeInfinity;
        foreach (double x in d) m = Math.Max(m, x);
        return m;
    }

    private static double Min(ReadOnlySpan<double> d)
    {
        double m = double.PositiveInfinity;
        foreach (double x in d) m = Math.Min(m, x);
        return m;
    }

    private static double Spread(ReadOnlySpan<double> d) => Max(d) - Min(d);

    // ------------------------------------------------------------------------- events from the leg (same step order)

    /// <summary>The cam released the leg. Reference: <c>doRelease()</c>.</summary>
    public void OnRelease()
    {
        Winch = false;
        Sequence = Sequence == HopSequence.Idle ? HopSequence.Idle : HopSequence.Air;
        Mat3 rh = Mat3.FromQuat(Estimator.Attitude);
        LaunchTilt = new Vec2(rh.M02, rh.M12);
    }

    /// <summary>Lift-off detected. Reference: the <c>prevPhase !== 'FLIGHT'</c> block of <c>Robot.step</c>.</summary>
    public void OnLiftoff(double t, HopperInput input)
    {
        if (_tdT is { } td)
        {
            double ts = t - td;
            if (ts < 0.15) _tsEst = (_tsEst ?? 0.045) * 0.6 + ts * 0.4;
        }
        Estimator e = Estimator;
        double vz = Math.Max(0.5, e.Velocity.Z);
        _launchVz = e.Velocity.Z;
        _brake = false;
        _launchEst = e.Position;
        _launchLean = Math.Asin(Math.Min(1, MathUtil.Hypot(_leanRefX, _leanRefY)));
        _spin = _p.ScanSpin != 0 && !input.Scan && !input.CameraDue
            ? new Spin { Yaw0 = e.Attitude.Yaw, Amount = _p.ScanSpin, T = Math.Max(0.25, 2 * vz / _p.G * 0.8), Unwrap = e.Attitude.Yaw }
            : null;
    }

    /// <summary>Touchdown detected. <paramref name="kineticEnergy"/> and <paramref name="springEnergy"/> are measured
    /// at touchdown for learning how much landing energy the ratchet captures.</summary>
    public void OnTouchdown(double t, double kineticEnergy, double springEnergy)
    {
        _spin = null;
        _tdT = t;
        if (_launchEst is { } le)
        {
            Vec3 p = Estimator.Position;
            HopEstimate = (MathUtil.Hypot(p.X - le.X, p.Y - le.Y), _launchLean, (HopEstimate?.Count ?? 0) + 1);
        }
        _tdKE = kineticEnergy;
        _tdE0 = springEnergy;
    }

    /// <summary>Landing compression finished: learn the captured energy fraction.</summary>
    public void OnCompressionDone(double springEnergyNow)
    {
        if (_tdKE > 0.05)
        {
            double eta = (springEnergyNow - _tdE0) / _tdKE;
            if (eta > 0.1 && eta < 1.2) _capEta = (_capEta is { } c && c != 0 ? c : 0.7) * 0.6 + eta * 0.4;
            _tdKE = 0;
        }
    }
}
