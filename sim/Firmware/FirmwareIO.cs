using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Firmware;

/// <summary>Leg/body state as the firmware classifies it. Reference: <c>robot.phase</c>.</summary>
public enum HopPhase
{
    /// <summary>Standing on the foot, ratchet holding.</summary>
    Locked,
    /// <summary>Landing: the leg is being compressed.</summary>
    Compress,
    /// <summary>Released: the spring pushes off.</summary>
    Push,
    Flight,
    Fallen,
}

/// <summary>
/// Everything the robot's firmware may read: sensor readings and the state of its own actuators.
/// Never the true pose or velocity (docs/ARCHITECTURE.md). Implemented by the robot.
/// The leg encoder, ratchet position and foot switch are modelled as ideal sensors, as in the reference.
/// </summary>
public interface IHopperSensors
{
    /// <summary>IMU readings (body frame).</summary>
    Vec3 Gyro { get; }
    Vec3 Acc { get; }
    bool AccClipped { get; }
    /// <summary>Leg compression [m] from the leg encoder (0 = fully extended) and its rate [m/s].</summary>
    double LegCompression { get; }
    double LegCompressionRate { get; }
    /// <summary>Ratchet floor position [m] (winch encoder).</summary>
    double RatchetPosition { get; }
    /// <summary>True while the ratchet is engaged (false between release and re-latch).</summary>
    bool RatchetEngaged { get; }
    /// <summary>Raw foot switch (force above threshold).</summary>
    bool FootSwitch { get; }
    /// <summary>Debounced foot contact (15 ms).</summary>
    bool Contact { get; }
    HopPhase Phase { get; }
    /// <summary>Time in the current flight [s].</summary>
    double FlightTime { get; }
    /// <summary>Battery terminal voltage [V].</summary>
    double BatteryVoltage { get; }
    bool Armed { get; }
}
