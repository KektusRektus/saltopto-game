using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>How the robot hops from one hop to the next. Reference: <c>P.gait</c>.</summary>
public enum Gait
{
    /// <summary>Settle after each landing.</summary>
    Stop,
    /// <summary>Wind and fire again without a pause.</summary>
    Chain,
    /// <summary>Pre-wind in flight, release on landing (Salto style).</summary>
    Pogo,
}

/// <summary>Where the leg is aimed for touchdown. Reference: <c>P.landMode</c>.</summary>
public enum LandMode
{
    /// <summary>Leg along the estimated velocity at touchdown.</summary>
    Estimator,
    /// <summary>Mirror the launch tilt.</summary>
    Mirror,
}

/// <summary>
/// Parameters of the VS1 hopper: body, leg, ratchet, winch, props, battery, controller, IMU and the power draw of
/// the parts not simulated yet. Defaults are <c>defaultParams()</c> in reference/core.js. SI units, angles in rad.
/// Only the "ring" airframe (4 tangential props) is ported; see docs/DECISIONS.md.
/// </summary>
public sealed record HopperParams
{
    public double G { get; init; } = 9.81;

    // ---- masses and inertia
    /// <summary>Body mass [kg] (everything but the foot).</summary>
    public double BodyMass { get; init; } = 0.0517;
    /// <summary>Foot mass [kg] (moves with the leg).</summary>
    public double FootMass { get; init; } = 0.004;
    /// <summary>Principal moments of inertia of the body [kg m^2].</summary>
    public Vec3 Inertia { get; init; } = new(0.0517 * (0.035 * 0.035), 0.0517 * (0.035 * 0.035), 0.0517 * (0.025 * 0.025));

    // ---- leg
    /// <summary>Leg length fully extended, COM to foot [m].</summary>
    public double LegExtended { get; init; } = 0.10;
    /// <summary>Leg stroke [m].</summary>
    public double Stroke { get; init; } = 0.05;
    /// <summary>Lever ratio between foot travel and spring travel.</summary>
    public double Lever { get; init; } = 0.70;
    public int SpringCount { get; init; } = 2;
    /// <summary>Spring rate of one extension spring [N/m].</summary>
    public double SpringRate { get; init; } = 400;
    /// <summary>Spring preload [N].</summary>
    public double SpringPreload { get; init; } = 2.0;
    /// <summary>Leg offset from the body axis along body x [m] (build asymmetry).</summary>
    public double LegOffset { get; init; } = 0.0005;
    /// <summary>Ratchet tooth pitch [m] (0.2 mm ~ one-way roller clutch).</summary>
    public double Tooth { get; init; } = 0.0002;
    /// <summary>End stop and ratchet stiffness [N/m] and damping [N s/m].</summary>
    public double StopStiffness { get; init; } = 3e5;
    public double StopDamping { get; init; } = 150;

    // ---- contacts
    public double FootNormalStiffness { get; init; } = 2e5;
    public double FootNormalDamping { get; init; } = 60;
    /// <summary>Foot damping while separating (vn &gt; 0).</summary>
    public double FootSeparationDamping { get; init; } = 80;
    public double FootTangentStiffness { get; init; } = 1e5;
    public double FootTangentDamping { get; init; } = 60;
    public double FootFriction { get; init; } = 0.7;
    public double HullNormalStiffness { get; init; } = 2500;
    public double HullNormalDamping { get; init; } = 6;
    public double HullTangentStiffness { get; init; } = 1500;
    public double HullTangentDamping { get; init; } = 3;
    public double HullFriction { get; init; } = 0.5;

    // ---- props (ring airframe)
    /// <summary>Prop arm radius [m] and height above the COM [m].</summary>
    public double ArmRadius { get; init; } = 0.03;
    public double ArmHeight { get; init; } = 0.045;
    /// <summary>Max thrust per motor at <see cref="VRef"/> [N]; scales with voltage squared.</summary>
    public double ThrustMaxRef { get; init; } = 0.20;
    public double VRef { get; init; } = 3.9;
    /// <summary>Idle thrust per motor [N].</summary>
    public double ThrustIdle { get; init; } = 0.02;
    /// <summary>Adaptive idle: lower idle thrust when standing calm.</summary>
    public bool AdaptiveIdle { get; init; } = true;
    public double ThrustIdleLow { get; init; } = 0.005;
    /// <summary>Thrust time constants up / down [s].</summary>
    public double TauUp { get; init; } = 0.025;
    public double TauDown { get; init; } = 0.045;
    /// <summary>Drag torque per newton of thrust [m].</summary>
    public double DragTorquePerThrust { get; init; } = 0.012;
    /// <summary>Motor power model: P = PRef (T/TRef)^1.5 + P0 [W].</summary>
    public double MotorPowerRef { get; init; } = 2.4;
    public double MotorThrustRef { get; init; } = 0.075;
    public double MotorPowerIdle { get; init; } = 0.05;

    // ---- aerodynamics
    public double AirDensity { get; init; } = 1.2;
    /// <summary>Drag coefficient times area [m^2].</summary>
    public double DragArea { get; init; } = 1.05 * 0.0035;
    public double RotationalDrag { get; init; } = 2e-7;
    public Vec3 Wind { get; init; } = Vec3.Zero;

    // ---- winch (N20 gearmotor on a drum)
    public double GearmotorVNominal { get; init; } = 6;
    public double GearmotorRpm { get; init; } = 200;
    /// <summary>Stall torque [N m] and stall current [A] at nominal voltage; no-load current [A].</summary>
    public double GearmotorStallTorque { get; init; } = 0.196;
    public double GearmotorStallCurrent { get; init; } = 0.7;
    public double GearmotorNoLoadCurrent { get; init; } = 0.06;
    public double DrumRadius { get; init; } = 0.004;
    public double WinchEfficiency { get; init; } = 0.85;
    /// <summary>Stop winding this far before the release point [m].</summary>
    public double PreStop { get; init; } = 0.003;

    // ---- constant electrical loads [W] (parts that are not simulated yet)
    public double PowerFlightController { get; init; } = 0.25;
    public double PowerEsp { get; init; } = 0.45;
    public double PowerFpv { get; init; } = 1.5;
    public bool FpvOn { get; init; } = true;
    /// <summary>The dToF sensor on this robot.</summary>
    public Sensors.TofParams Tof { get; init; } = new();
    /// <summary>dToF average power [W]. Reference: <c>tofPower(P)</c>.</summary>
    public double PowerTof => Sensors.TofOptics.Power(Tof);
    /// <summary>The ESP32-CAM on this robot (fitted by <see cref="World.AddHopper"/>).</summary>
    public Sensors.CameraParams Camera { get; init; } = new();
    /// <summary>ESP32-CAM power [W]: idle, extra while taking a still, extra for the LED while grabbing.
    /// Reference: <c>camIdle, camPActive, camPLed</c>.</summary>
    public double PowerCameraIdle { get; init; } = 0.08;
    public double PowerCameraActive { get; init; } = 0.45;
    public double PowerCameraLed { get; init; } = 0.6;

    /// <summary>Line laser module next to the camera.</summary>
    public Sensors.LaserParams Laser { get; init; } = new();

    // ---- strobe payload (not in the reference): a xenon flash next to the camera
    /// <summary>How far the flash dazzles [m].</summary>
    public double StrobeRange { get; init; } = 4.0;
    /// <summary>Time to recharge the flash capacitor [s].</summary>
    public double StrobeRecharge { get; init; } = 6.0;
    /// <summary>Draw while the capacitor charges [W] (≈ 5 J per flash).</summary>
    public double PowerStrobe { get; init; } = 0.8;

    // ---- battery (1S LiHV)
    public double CapacityAh { get; init; } = 0.30;
    public double InternalResistance { get; init; } = 0.15;

    // ---- controller
    public double FlightWn { get; init; } = 16;
    public double FlightZeta { get; init; } = 1.0;
    public double StanceWn { get; init; } = 11;
    public double StanceZeta { get; init; } = 1.0;
    public double StanceKi { get; init; } = 1.5;
    public double YawKp { get; init; } = 8;
    public bool GravityFeedForward { get; init; } = true;
    public LandMode LandMode { get; init; } = LandMode.Estimator;
    public double MirrorK { get; init; } = 0.9;
    public double TouchdownAlign { get; init; } = 0.9;
    public double TouchdownMaxTilt { get; init; } = 20 * MathUtil.Deg;
    /// <summary>Lean reference rate [1/s] and acceleration [1/s^2] limits (sin of tilt).</summary>
    public double LeanRate { get; init; } = 0.6;
    public double LeanAcc { get; init; } = 4.0;
    /// <summary>Assists choose the lean for each hop between these limits [rad]. Reference: <c>adaptiveLean, leanMin, leanMax</c>.</summary>
    public bool AdaptiveLean { get; init; } = true;
    /// <summary>The go-to assist turns the robot to face where it hops, so the forward-looking dToF sees what lies
    /// ahead (the drift of hopping builds up along the hop direction). Not in the reference (docs/LOCALIZATION.md).</summary>
    public bool AssistFacesTarget { get; init; }
    /// <summary>No acknowledgement for a while: hop back along the breadcrumbs until the base is heard again
    /// (<see cref="Firmware.LinkRecovery"/>). Not in the reference; on in the game, off by default.</summary>
    public bool RetraceOnLinkLoss { get; init; }
    /// <summary>Turn rate limit while facing the target [rad/s].</summary>
    public double AssistTurnRate { get; init; } = 1.5;
    /// <summary>Heading error above which the assist turns on the spot before hopping [rad].</summary>
    public double AssistTurnFirst { get; init; } = 25 * MathUtil.Deg;
    public double LeanMin { get; init; } = 3 * MathUtil.Deg;
    public double LeanMax { get; init; } = 16 * MathUtil.Deg;
    public double ReleaseTolerance { get; init; } = 1.5 * MathUtil.Deg;
    public double ReleaseRateTolerance { get; init; } = 0.4;
    public Gait Gait { get; init; } = Gait.Chain;
    public double PogoVMax { get; init; } = 1.2;
    public double PogoK { get; init; } = 0.05;
    /// <summary>Yaw spin per flight for scanning [rad] (0 = off).</summary>
    public double ScanSpin { get; init; } = 0;
    /// <summary>Static scan yaw rate [rad/s].</summary>
    public double ScanRate { get; init; } = 180 * MathUtil.Deg;
    /// <summary>A bottom-out harder than this [g] breaks the leg.</summary>
    public double GBreak { get; init; } = 150;

    // ---- IMU and estimator
    public double GyroBias { get; init; } = 0.4 * MathUtil.Deg;
    public double GyroNoise { get; init; } = 0.004;
    public double AccBias { get; init; } = 0.05;
    public double AccNoise { get; init; } = 0.03;
    public double AccClip { get; init; } = 16 * 9.81;
    public double MahonyKp { get; init; } = 2.0;
    public double MahonyKi { get; init; } = 0.6;
    /// <summary>Bench gyro calibration before arming (yaw bias is not observable later).</summary>
    public bool GyroCalibration { get; init; } = true;
    /// <summary>Velocity kept at lift-off (momentum shared with the foot at the end stop).</summary>
    public double LiftoffK { get; init; } = 0.95;
}
