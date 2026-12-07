using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots;

/// <summary>
/// What the world, the creatures, the mission and the operator's terminal need from any unit (hopper, walker): its
/// true state (truth side), its sensors and radio, its power, the strobe, and the base station's pose correction.
/// </summary>
public interface IRobot
{
    Vec3 Position { get; }
    Vec3 Velocity { get; }
    Quat Attitude { get; }
    bool Fallen { get; }
    /// <summary>Down a rebar pit.</summary>
    bool Trapped { get; }
    /// <summary>Powered and running (false: battery flat or broken).</summary>
    bool Armed { get; }
    Battery Battery { get; }
    PowerBreakdown Power { get; }

    Radio.RadioLink? Radio { get; }
    Sensors.TofSensor? Tof { get; }
    Sensors.CameraSensor? Camera { get; }

    /// <summary>When the strobe's capacitor is charged again [s].</summary>
    double StrobeReadyAt { get; set; }
    int StrobeFlashes { get; set; }
    double StrobeRange { get; }
    double StrobeRecharge { get; }

    /// <summary>Loud moments a creature can hear (a hopper's lift-offs, a walker's footfalls); counts up.</summary>
    int Noises { get; }

    /// <summary>Something hit it: velocity change [m/s] and spin change [rad/s].</summary>
    void Kick(Vec3 dv, Vec3 dw);

    /// <summary>Times its odometry restarted (packets carry it).</summary>
    int ResetCount { get; }
    /// <summary>The base station's correction its pose estimate holds (packets carry it).</summary>
    Protocol.MapCorrection? AppliedCorrection { get; }
    int CorrectionsApplied { get; }
    /// <summary>The base station's correction arrived over the radio.</summary>
    void ReceiveCorrection(Protocol.MapCorrection c);

    /// <summary>The settings of its modules as they are on the unit now (null: not fitted).</summary>
    ModuleSettings Modules { get; }
    /// <summary>New module settings arrived over the radio (modules it does not carry are ignored).</summary>
    void Configure(ModuleSettings m);
    /// <summary>Settings changes applied so far.</summary>
    int ConfigsApplied { get; }
}
