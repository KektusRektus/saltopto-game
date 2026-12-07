using System;
using System.Collections.Generic;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>Something that happened to a robot (lift-off, touchdown, release, fell, broken, battery empty).</summary>
/// <param name="Value">Event-specific number: speed at lift-off [m/s], apex height at touchdown [m], spring energy at
/// release [J], g at breakage.</param>
/// <param name="Value2">Hop length at touchdown [m], kinetic energy at lift-off [J].</param>
public readonly record struct RobotEvent(double T, string Name, double Value = 0, double Value2 = 0);

/// <summary>Simulation clock as one robot step sees it.</summary>
/// <param name="T">Time at the start of the step [s].</param>
/// <param name="EstimatorTick">The 1 kHz estimator runs in this step.</param>
/// <param name="ControlTick">The 1 kHz controller runs in this step.</param>
public readonly record struct StepClock(double T, bool EstimatorTick, bool ControlTick, double EstimatorDt, double ControlDt);

/// <summary>
/// The VS1 hopper: rigid body plus a foot point mass on a prismatic leg (<see cref="HopperLeg"/>), four attitude props
/// (<see cref="PropRing"/>), penalty contacts with stick/slip friction for the foot and eleven hull points, quadratic
/// drag, 1S battery, IMU and its firmware. Reference: <c>class Robot</c> in reference/core.js; the step order and every
/// expression follow it so the golden test can compare trajectories.
/// </summary>
public sealed class Hopper : IHopperSensors, IRobot
{
    /// <summary>Hull contact points in the body frame [m]. Reference: <c>HULL</c>.</summary>
    public static readonly Vec3[] HullPoints =
    {
        new(0, 0, 0.065), new(0.045, 0, 0.045), new(-0.045, 0, 0.045), new(0, 0.045, 0.045), new(0, -0.045, 0.045),
        new(0.03, 0, -0.02), new(-0.03, 0, -0.02), new(0, 0.03, -0.02), new(0, -0.03, -0.02), new(0.03, 0.02, 0.01),
        new(-0.03, -0.02, 0.01),
    };

    private HopperParams _p;
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly List<RobotEvent> _events = new();

    private Vec3? _footAnchor;
    private readonly Vec3?[] _hullAnchor = new Vec3?[HullPoints.Length];
    private Vec3 _aPrev;
    private double _noFootT;
    private double _gNow = 1;
    private double _fallT, _stableT, _curApex;
    private (double T, Vec3 P, Vec3 V)? _lastLiftoff;

    public Hopper(HopperParams p, ITerrain terrain, Rng rng, Vec2 spawn, double yaw = Math.PI / 2)
    {
        _p = p;
        _terrain = terrain;
        _rng = rng;
        Leg = new HopperLeg(p);
        Props = new PropRing(p);
        Battery = new Battery(p.CapacityAh, p.InternalResistance);
        Imu = new Imu(p, rng);
        Assist = new GoToAssist(this);
        Firmware = new HopperFirmware(p, Props, this, new Estimator(p, default, Quat.Identity, Vec3.Zero)); // replaced in Reset
        Reset(spawn, yaw);
    }

    public HopperParams Params => _p;
    /// <summary>Commands as they arrived on board (the operator or an autonomy layer writes them).</summary>
    public HopperInput Input { get; } = new();
    public HopperLeg Leg { get; }
    public PropRing Props { get; }
    public Battery Battery { get; }
    public Imu Imu { get; }
    public HopperFirmware Firmware { get; private set; }
    /// <summary>On-board point-and-click (idle until given a target).</summary>
    public GoToAssist Assist { get; }
    /// <summary>Retraces its steps when the radio goes quiet (null = off).</summary>
    public LinkRecovery? Recovery { get; internal set; }
    /// <summary>The dToF sensor, if fitted (<see cref="World.AddHopper"/>).</summary>
    public Sensors.TofSensor? Tof { get; internal set; }
    /// <summary>Time of the last dToF frame [s] (scheduled by <see cref="World.Step"/>).</summary>
    internal double TofLastTime { get; set; }
    /// <summary>The ESP32-CAM, if fitted (<see cref="World.AddHopper"/>).</summary>
    public Sensors.CameraSensor? Camera { get; internal set; }
    /// <summary>Stills being processed on the ESP32, sent when ready (ordered by ready time).</summary>
    internal List<(double Ready, Protocol.Packet Packet)> CameraOut { get; } = new();

    /// <summary>The line laser next to the camera (null = not fitted).</summary>
    public Sensors.LaserLine? Laser { get; set; }
    /// <summary>The radio, if fitted (<see cref="World.FitRadio"/>).</summary>
    public Radio.RadioLink? Radio { get; internal set; }
    internal double ChannelLastTime { get; set; }
    internal double CorrectionLastTime { get; set; }

    /// <summary>Estimator restarts so far (each <see cref="Reset"/>); sent with every frame.</summary>
    public int ResetCount { get; private set; }
    /// <summary>The base station's correction currently applied to the estimate, and one waiting to be applied.</summary>
    public Protocol.MapCorrection? AppliedCorrection { get; private set; }
    public Protocol.MapCorrection? PendingCorrection { get; private set; }
    public int CorrectionsApplied { get; private set; }

    /// <summary>The operator's settings (gait, scans, assist, dToF, camera) as they are on the robot now.</summary>
    public RobotConfig Config => RobotConfig.From(_p);

    /// <summary>New operator settings arrived over the radio: the firmware, the go-to assist, the dToF and the camera
    /// use them from the next tick on (the hardware stays). The dToF keeps its random stream; the camera its exposure.</summary>
    public void Configure(RobotConfig c)
    {
        HopperParams before = _p;
        _p = c.ApplyTo(_p);
        Firmware.Params = _p;
        if (Tof is { } tof && tof.Params != _p.Tof) tof.Params = _p.Tof;
        if (Camera is { } cam && cam.Params != _p.Camera) cam.Params = _p.Camera;
        if (Laser is { Busy: false } laser && laser.Params != _p.Laser) laser.Params = _p.Laser;
        if (before != _p) ConfigsApplied++;
    }

    /// <summary>Settings changes applied so far.</summary>
    public int ConfigsApplied { get; private set; }

    public ModuleSettings Modules => new()
    {
        Hop = new HopDrive { Gait = _p.Gait, ScanSpin = _p.ScanSpin, ScanRate = _p.ScanRate, AssistFacesTarget = _p.AssistFacesTarget, AdaptiveLean = _p.AdaptiveLean },
        Tof = Tof is null ? null : _p.Tof,
        Camera = Camera is null ? null : _p.Camera,
        Led = Camera is null ? null : LedParams.Of(_p.Camera),
        Laser = Laser is null ? null : _p.Laser,
    };

    public void Configure(ModuleSettings m)
    {
        RobotConfig c = Config;
        if (m.Hop is { } d)
            c = c with { Gait = d.Gait, ScanSpin = d.ScanSpin, ScanRate = d.ScanRate, AssistFacesTarget = d.AssistFacesTarget, AdaptiveLean = d.AdaptiveLean };
        if (m.Tof is { } t && Tof is not null) c = c with { Tof = t };
        if (m.Camera is { } cam && Camera is not null) c = c with { Camera = cam with { Led = c.Camera.Led, LedK = c.Camera.LedK } };
        if (m.Led is { } led && Camera is not null) c = c with { Camera = led.Into(c.Camera) };
        if (m.Laser is { } l && Laser is not null) c = c with { Laser = l };
        Configure(c);
    }

    /// <summary>A correction arrived over the radio; it is applied while standing. Reference: <c>receiveCorrection</c>.</summary>
    public void ReceiveCorrection(Protocol.MapCorrection c) => PendingCorrection = c;

    // ---- true state (never visible to the firmware)
    /// <summary>Body COM position [m], velocity [m/s] (world).</summary>
    public Vec3 Position { get; private set; }
    public Vec3 Velocity { get; private set; }
    /// <summary>Body attitude (body -> world) and angular rate in the body frame [rad/s].</summary>
    public Quat Attitude { get; private set; }
    public Vec3 AngularVelocity { get; private set; }
    /// <summary>Foot position (world) [m].</summary>
    public Vec3 FootPosition { get; private set; }

    public HopPhase Phase { get; private set; } = HopPhase.Locked;
    public bool Contact { get; private set; } = true;
    public bool HullContact { get; private set; }
    public bool Armed { get; private set; } = true;
    public bool Fallen { get; private set; }
    /// <summary>Down a hole deeper than <see cref="TrapDepth"/> (a rebar pit): caught in the bars, the leg cannot
    /// fire any more. Not in the reference.</summary>
    public bool Trapped { get; private set; }
    public const double TrapDepth = 0.3;

    /// <summary>When the strobe's capacitor is charged again [s].</summary>
    public double StrobeReadyAt { get; set; }
    public int StrobeFlashes { get; set; }
    double IRobot.StrobeRange => _p.StrobeRange;
    double IRobot.StrobeRecharge => _p.StrobeRecharge;
    /// <summary>The creatures hear every lift-off.</summary>
    int IRobot.Noises => Hops;

    /// <summary>Something hit the robot: velocity and angular velocity change at once (same frames as the state).</summary>
    public void Kick(Vec3 dv, Vec3 dw)
    {
        Velocity += dv;
        AngularVelocity += dw;
    }
    public bool Broken { get; private set; }
    public bool Slipping { get; private set; }
    /// <summary>Normal force on the foot [N], and the full contact force (world).</summary>
    public double FootNormalForce { get; private set; }
    public Vec3 FootForce { get; private set; }
    /// <summary>Filtered acceleration in g, its maximum overall and in the current hop.</summary>
    public double GNow => _gNow;
    public double GMax { get; private set; }
    public double GHop { get; private set; }
    public int Hops { get; private set; }
    public double FlightTime { get; private set; }
    /// <summary>Apex height above the lift-off point [m] and horizontal length [m] of the last real hop.</summary>
    public double LastApex { get; private set; }
    public double LastHopLength { get; private set; }
    /// <summary>Spring energy at the last release [J].</summary>
    public double ReleaseEnergy { get; private set; }
    /// <summary>Last place the robot stood still and upright (foot position, heading).</summary>
    public (Vec2 Xy, double Yaw)? LastStable { get; private set; }
    /// <summary>Horizontal distance travelled [m].</summary>
    public double Distance { get; private set; }
    /// <summary>Electrical power of the last step by consumer [W] and energy so far by consumer [J].</summary>
    public PowerBreakdown Power { get; private set; }
    public PowerBreakdown Energy { get; private set; }
    public IReadOnlyList<RobotEvent> Events => _events;

    /// <summary>Puts the robot on the ground at <paramref name="xy"/>, upright, facing <paramref name="yaw"/>.
    /// The estimator restarts from this pose and the IMU is calibrated again (hard reset).</summary>
    public void Reset(Vec2 xy, double yaw)
    {
        double zg = _terrain.TopAt(xy.X, xy.Y);
        Position = new Vec3(xy.X, xy.Y, zg + _p.LegExtended + 0.003);
        Velocity = Vec3.Zero;
        Attitude = Quat.FromAxisAngle(Vec3.UnitZ, yaw);
        AngularVelocity = Vec3.Zero;
        Leg.Reset();
        Props.Reset();
        _footAnchor = null;
        Array.Clear(_hullAnchor);
        _aPrev = Vec3.Zero;
        ResetCount++; // the estimator restarts from the true pose
        AppliedCorrection = PendingCorrection = null;
        Armed = true;
        Fallen = Broken = Trapped = false;
        _fallT = 0;
        Contact = true;
        FootForce = Vec3.Zero;
        FootNormalForce = 0;
        Slipping = false;
        HullContact = false;
        _lastLiftoff = null;
        LastApex = 0;
        _curApex = 0;
        GMax = GHop = 0;
        _stableT = 0;
        Phase = HopPhase.Locked;
        var estimator = new Estimator(_p, Position, Attitude, Imu.CalibrateGyro());
        Firmware = new HopperFirmware(_p, Props, this, estimator);
        Firmware.Reset();
    }

    // ---- IHopperSensors (what the firmware may read)
    Vec3 IHopperSensors.Gyro => Imu.Gyro;
    Vec3 IHopperSensors.Acc => Imu.Acc;
    bool IHopperSensors.AccClipped => Imu.Clipped;
    double IHopperSensors.LegCompression => Leg.Compression;
    double IHopperSensors.LegCompressionRate => Leg.CompressionRate;
    double IHopperSensors.RatchetPosition => Leg.RatchetPosition;
    bool IHopperSensors.RatchetEngaged => Leg.RatchetEngaged;
    bool IHopperSensors.FootSwitch => FootNormalForce > 0.03;
    double IHopperSensors.BatteryVoltage => Battery.Voltage;

    /// <summary>Advances the robot by <paramref name="dt"/> [s]. Reference: <c>Robot.step(dt, input, sim)</c>.</summary>
    public void Step(double dt, HopperInput input, StepClock clock)
    {
        HopperParams P = _p;
        double V = Battery.UpdateVoltage();
        if (Battery.Soc <= 0.001 && Armed)
        {
            Armed = false;
            _events.Add(new RobotEvent(clock.T, "battery empty"));
        }

        if (clock.EstimatorTick)
        {
            Imu.Sample(AngularVelocity, Attitude, _aPrev);
            Firmware.Estimator.Update(clock.EstimatorDt, this, Sum(Firmware.ThrustCommand));
        }
        if (input.StickWorld is { } w)
        {
            // A direction in the world, turned into a stick on board with the robot's own up-to-date heading.
            double yw = Firmware.Estimator.Attitude.Yaw, c = Math.Cos(-yw), sn = Math.Sin(-yw);
            input.Stick = new Vec2(c * w.X - sn * w.Y, sn * w.X + c * w.Y);
        }
        Firmware.Pilot(dt, input);
        // a map correction from the base station is applied while standing (foot pinned, nothing in flight to upset)
        if (PendingCorrection is { } pc && clock.ControlTick && Contact && Phase == HopPhase.Locked && Firmware.Sequence != HopSequence.Fire)
        {
            Firmware.ApplyCorrection(AppliedCorrection ?? Protocol.MapCorrection.Zero, pc);
            AppliedCorrection = pc;
            PendingCorrection = null;
            CorrectionsApplied++;
        }
        if (clock.ControlTick) Firmware.Control(clock.ControlDt, input, V);

        Props.UpdateLag(dt);

        Mat3 R = Mat3.FromQuat(Attitude);
        var u = new Vec3(R.M02, R.M12, R.M22);
        var xb = new Vec3(R.M00, R.M10, R.M20);
        var F = new Vec3(0, -0.0, -P.BodyMass * P.G);
        Vec3 Tq = Vec3.Zero;
        Vec3 wW = R * AngularVelocity;

        // props
        Props.AddForces(R, ref F, ref Tq);
        // aero drag with wind
        Vec3 vr = Velocity - P.Wind;
        double sp = vr.Length;
        Vec3 Fd = vr * (-0.5 * P.AirDensity * P.DragArea * sp);
        F = F + Fd;
        double wl = AngularVelocity.Length;
        Vec3 Td = R * (AngularVelocity * (-P.RotationalDrag * wl));
        Tq = Tq + Td;

        // ---- foot
        double s = P.LegExtended - Leg.Compression;
        Vec3 rf = xb * P.LegOffset + u * (-s);
        Vec3 fp = Position + rf;
        FootPosition = fp;
        Vec3 vf = (Velocity + Vec3.Cross(wW, rf)) + u * Leg.CompressionRate;
        Vec3 G = Vec3.Zero;
        Levels.Contact? cq = _terrain.Contact(fp);
        Slipping = false;
        if (cq is { } footContact)
        {
            Vec3 n = footContact.Normal;
            double pen = Math.Min(footContact.Depth, 0.03);
            double vn = Vec3.Dot(vf, n);
            double cN = vn < 0 ? P.FootNormalDamping : P.FootSeparationDamping;
            double Fn = P.FootNormalStiffness * pen - cN * vn;
            if (Fn < 0) Fn = 0;
            _footAnchor ??= fp;
            Vec3 disp = fp - _footAnchor.Value;
            disp = disp - n * Vec3.Dot(disp, n);
            Vec3 vt = vf - n * vn;
            Vec3 Ft = disp * -P.FootTangentStiffness - vt * P.FootTangentDamping;
            double ftl = Ft.Length;
            if (ftl > P.FootFriction * Fn)
            {
                Ft = Ft * ((P.FootFriction * Fn) / MathUtil.OrOne(ftl));
                _footAnchor = fp + Ft * (1 / P.FootTangentStiffness);
                Slipping = Fn > 0.05;
            }
            G = n * Fn + Ft;
            FootNormalForce = Fn;
        }
        else
        {
            _footAnchor = null;
            FootNormalForce = 0;
        }
        double cImp = 0;
        FootForce = G;
        // contact with hysteresis (foot switch debounce, 15 ms)
        if (FootNormalForce > 0.03) _noFootT = 0; else _noFootT += dt;
        Contact = _noFootT < 0.015;

        // leg axial forces on the foot (positive = towards the body = compressing)
        double c0 = Leg.Compression, cd0 = Leg.CompressionRate;
        double Fs = Leg.SpringForce(c0);
        double Fint = -Fs;
        if (c0 < 0)
        {
            double f = P.StopStiffness * (-c0) - P.StopDamping * cd0;
            if (f > 0) { Fint += f; cImp += P.StopDamping; }
        }
        if (c0 > P.Stroke)
        {
            double f = -(P.StopStiffness * (c0 - P.Stroke) + P.StopDamping * cd0);
            if (f < 0) { Fint += f; cImp += P.StopDamping; }
        }
        Leg.RatchetForce = 0;
        if (Leg.RatchetEngaged && c0 < Leg.RatchetPosition)
        {
            double fr = P.StopStiffness * (Leg.RatchetPosition - c0) - P.StopDamping * cd0;
            if (fr > 0) { Fint += fr; Leg.RatchetForce = fr; cImp += P.StopDamping; }
        }
        Leg.SpringForceNow = Fs;
        double Gu = Vec3.Dot(G, u);
        Vec3 wxr = Vec3.Cross(wW, Vec3.Cross(wW, rf));
        double Fax = Fint + Gu + P.FootMass * Vec3.Dot(new Vec3(0, 0, -P.G), u) - P.FootMass * Vec3.Dot(_aPrev, u) - P.FootMass * Vec3.Dot(wxr, u);
        // Implicit treatment of the stiff stop/ratchet damping on the tiny foot mass; the body gets the same
        // (implicit) damping force so momentum is conserved.
        double cdNew = (cd0 + dt * (Fax + cImp * cd0) / P.FootMass) / (1 + dt * cImp / P.FootMass);
        double FintEff = Fint + cImp * (cd0 - cdNew);
        // reaction on the body
        Vec3 Fbody = u * -FintEff;
        Vec3 Gperp = G - u * Gu;
        Vec3 gPerp = new Vec3(0, 0, -P.FootMass * P.G) - u * (-P.FootMass * P.G * u.Z);
        Vec3 Flat = Gperp + gPerp;
        F = F + (Fbody + Flat);
        Tq = Tq + Vec3.Cross(rf, Fbody + Flat);

        // ---- hull contacts
        HullContact = false;
        for (int i = 0; i < HullPoints.Length; i++)
        {
            Vec3 rw = R * HullPoints[i];
            Vec3 pw = Position + rw;
            Levels.Contact? hc = _terrain.Contact(pw);
            if (hc is not { } hull)
            {
                _hullAnchor[i] = null;
                continue;
            }
            HullContact = true;
            Vec3 n = hull.Normal;
            double pen = Math.Min(hull.Depth, 0.03);
            Vec3 vp = Velocity + Vec3.Cross(wW, rw);
            double vn = Vec3.Dot(vp, n);
            double Fn = Math.Max(0, P.HullNormalStiffness * pen - P.HullNormalDamping * vn);
            _hullAnchor[i] ??= pw;
            Vec3 disp = pw - _hullAnchor[i]!.Value;
            disp = disp - n * Vec3.Dot(disp, n);
            Vec3 vt = vp - n * vn;
            Vec3 Ft = disp * -P.HullTangentStiffness - vt * P.HullTangentDamping;
            double ftl = Ft.Length;
            if (ftl > P.HullFriction * Fn)
            {
                Ft = Ft * (P.HullFriction * Fn / MathUtil.OrOne(ftl));
                _hullAnchor[i] = pw + Ft * (1 / P.HullTangentStiffness);
            }
            Vec3 Fc = n * Fn + Ft;
            F = F + Fc;
            Tq = Tq + Vec3.Cross(rw, Fc);
        }

        // ---- integrate (semi-implicit Euler)
        Vec3 a = F * (1 / P.BodyMass);
        _aPrev = a;
        Velocity = Velocity + a * dt;
        Position = Position + Velocity * dt;
        Vec3 tb = R.TransposeMultiply(Tq);
        Vec3 I = P.Inertia, wv = AngularVelocity;
        var Iw = new Vec3(I.X * wv.X, I.Y * wv.Y, I.Z * wv.Z);
        Vec3 gy = Vec3.Cross(wv, Iw);
        AngularVelocity = new Vec3(
            wv.X + (tb.X - gy.X) / I.X * dt,
            wv.Y + (tb.Y - gy.Y) / I.Y * dt,
            wv.Z + (tb.Z - gy.Z) / I.Z * dt);
        Attitude = Attitude.Integrate(AngularVelocity, dt);
        Leg.CompressionRate = cdNew;
        Leg.Compression = c0 + cdNew * dt;

        double gRaw = (a - new Vec3(0, 0, -P.G)).Length / P.G;
        _gNow = _gNow + (gRaw - _gNow) * Math.Min(1, dt / 0.001);
        GMax = Math.Max(GMax, _gNow);
        GHop = Math.Max(GHop, _gNow);
        // a landing that bottoms the leg out this hard breaks the leg or the ratchet
        if (_gNow > P.GBreak && !Fallen)
        {
            Fallen = Broken = true;
            Armed = false;
            _events.Add(new RobotEvent(clock.T, "broken", _gNow));
        }

        // ---- ratchet / winch / release
        double Pw = 0;
        if (Leg.RatchetEngaged)
        {
            double c = Leg.Compression;
            if (c > Leg.RatchetPosition + P.Tooth) Leg.RatchetPosition = Math.Floor(c / P.Tooth) * P.Tooth;
            // in flight the winch only pre-winds up to the planned target
            double? airTarget = Firmware.AirTarget;
            bool airWind = Phase == HopPhase.Flight && airTarget is not null;
            bool windOn = Firmware.Winch && (!airWind || Leg.RatchetPosition < airTarget!.Value);
            if (windOn)
            {
                double vr2 = V / P.GearmotorVNominal;
                double wnl = P.GearmotorRpm * 2 * Math.PI / 60 * vr2, tst = P.GearmotorStallTorque * vr2;
                double ist = P.GearmotorStallCurrent * vr2, i0 = P.GearmotorNoLoadCurrent * vr2;
                double load = Math.Max(Leg.RatchetForce, Contact ? 0 : Leg.SpringForce(Leg.RatchetPosition));
                double tq = load * P.DrumRadius / P.WinchEfficiency;
                double om = tq >= tst ? 0 : wnl * (1 - tq / tst);
                Leg.WinchRate = om * P.DrumRadius;
                Leg.WinchCurrent = i0 + (ist - i0) * Math.Min(1, tq / tst);
                Pw = V * Leg.WinchCurrent;
                Leg.RatchetPosition = Math.Min(airWind ? Math.Min(P.Stroke - 0.004, airTarget!.Value) : P.Stroke,
                    Leg.RatchetPosition + Leg.WinchRate * dt);
            }
            else
            {
                Leg.WinchRate = 0;
                Leg.WinchCurrent = 0;
            }
            // the cam releases at the end of the stroke: driven there by the winch, or by a landing (pogo)
            if (Leg.RatchetPosition >= P.Stroke - 1e-7
                && (windOn || (P.Gait == Gait.Pogo && Contact && Firmware.Sequence != HopSequence.Idle)))
            {
                Leg.RatchetEngaged = false;
                Firmware.OnRelease();
                ReleaseEnergy = Leg.SpringEnergy(Leg.Compression);
                _events.Add(new RobotEvent(clock.T, "release", ReleaseEnergy));
            }
        }
        else
        {
            Leg.WinchRate = 0;
            Leg.WinchCurrent = 0;
            if (!Contact && Leg.Compression < 0.002)
            {
                Leg.RatchetEngaged = true;
                Leg.RatchetPosition = 0;
            }
        }

        // ---- phases, hops, apex
        HopPhase prevPhase = Phase;
        if (Fallen) Phase = HopPhase.Fallen;
        else if (!Contact) Phase = HopPhase.Flight;
        else if (!Leg.RatchetEngaged) Phase = HopPhase.Push;
        else if (Leg.CompressionRate > 0.02 && prevPhase != HopPhase.Locked) Phase = HopPhase.Compress;
        else Phase = HopPhase.Locked;
        if (prevPhase == HopPhase.Compress && Phase == HopPhase.Locked)
            Firmware.OnCompressionDone(Leg.SpringEnergy(Leg.RatchetPosition));
        if (prevPhase != HopPhase.Flight && Phase == HopPhase.Flight)
        {
            Hops++;
            _lastLiftoff = (clock.T, Position, Velocity);
            _curApex = Position.Z;
            GHop = 0;
            double ke = 0.5 * (P.BodyMass + P.FootMass) * Vec3.Dot(Velocity, Velocity);
            _events.Add(new RobotEvent(clock.T, "liftoff", Velocity.Length, ke));
            FlightTime = 0;
            Firmware.OnLiftoff(clock.T, input);
        }
        if (Phase == HopPhase.Flight)
        {
            _curApex = Math.Max(_curApex, Position.Z);
            FlightTime += dt;
        }
        if (prevPhase == HopPhase.Flight && Phase != HopPhase.Flight)
        {
            double apex = _curApex - (_lastLiftoff?.P.Z ?? 0);
            double hop = _lastLiftoff is { } lo ? MathUtil.Hypot(Position.X - lo.P.X, Position.Y - lo.P.Y) : 0;
            if (apex > 0.05)
            {
                LastApex = apex;
                LastHopLength = hop;
            }
            _events.Add(new RobotEvent(clock.T, "touchdown", apex, hop));
            Firmware.OnTouchdown(clock.T, 0.5 * (P.BodyMass + P.FootMass) * Vec3.Dot(Velocity, Velocity), Leg.SpringEnergy(Leg.RatchetPosition));
            if (_events.Count > 400) _events.RemoveRange(0, 200);
        }
        // fall detection
        double tilt = Math.Acos(MathUtil.Clamp(u.Z, -1, 1));
        if (!Fallen && ((tilt > 65 * MathUtil.Deg && (HullContact || Contact)) || (tilt > 40 * MathUtil.Deg && HullContact)))
        {
            _fallT += dt;
            if (_fallT > 0.4)
            {
                Fallen = true;
                _events.Add(new RobotEvent(clock.T, "fell"));
            }
        }
        else if (!Fallen) _fallT = 0;
        if (!Trapped && Position.Z < 0 && _terrain.Height(Position.X, Position.Y) < -TrapDepth)
        {
            Trapped = true;
            _events.Add(new RobotEvent(clock.T, "caught in rebar"));
        }
        if (Fallen || Trapped) Armed = false;
        // stable spot memory
        if (Phase == HopPhase.Locked && tilt < 6 * MathUtil.Deg && Velocity.Length < 0.1)
        {
            _stableT += dt;
            if (_stableT > 0.5) LastStable = (new Vec2(Position.X - rf.X, Position.Y - rf.Y), Attitude.Yaw);
        }
        else _stableT = 0;

        // ---- power & battery
        double Pp = Props.Power();
        double Pel = P.PowerFlightController + P.PowerEsp + (P.FpvOn ? P.PowerFpv : 0);
        double Ptof = P.PowerTof;
        double Prad = Radio?.Power(clock.T) ?? 0;
        double Pcam = P.PowerCameraIdle;
        if (Camera is { Last: { } still } cam && clock.T < cam.BusyUntil)
            Pcam += P.PowerCameraActive + (still.Led && clock.T < cam.LastTime + still.Timing.Grab ? LedParams.Of(P.Camera).Power(P.PowerCameraLed) : 0);
        if (clock.T < StrobeReadyAt) Pcam += P.PowerStrobe; // the payload (camera and strobe) on one line
        double Ptot = Pel + Pp + Pw + Ptof + Prad + Pcam;
        Power = new PowerBreakdown(Pel, Pp, Pw, Ptof, Prad, Pcam);
        Energy = Energy.Add(Power, dt);
        Battery.Draw(Ptot, V, dt);
        Distance += MathUtil.Hypot(Velocity.X, Velocity.Y) * dt;
    }

    private static double Sum(ReadOnlySpan<double> x)
    {
        double s = 0;
        foreach (double v in x) s = s + v;
        return s;
    }
}

/// <summary>Electrical power [W] (or energy [J]) by consumer.</summary>
/// <param name="Legs">A walker's leg servos.</param>
/// <param name="Lidar">A walker's lidar.</param>
public readonly record struct PowerBreakdown(double Electronics, double Props, double Winch, double Tof, double Radio, double Camera, double Legs = 0, double Lidar = 0)
{
    public double Total => Electronics + Props + Winch + Tof + Radio + Camera + Legs + Lidar;

    public PowerBreakdown Add(PowerBreakdown p, double dt) => new(
        Electronics + p.Electronics * dt, Props + p.Props * dt, Winch + p.Winch * dt,
        Tof + p.Tof * dt, Radio + p.Radio * dt, Camera + p.Camera * dt, Legs + p.Legs * dt, Lidar + p.Lidar * dt);
}
