using System.Collections.Generic;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Firmware;

public enum RecoveryState { Tracking, Retracing, Exhausted }

/// <summary>
/// Basic autonomy when the radio goes quiet: while acknowledgements come back the robot drops breadcrumbs (its own
/// estimated position every <see cref="Spacing"/> m); after <see cref="LostAfter"/> s without one it hops back along
/// them with the go-to assist until it hears the base again. Uses only what the robot knows (estimator, ESP-NOW
/// acks). Not in the reference (<see cref="HopperParams.RetraceOnLinkLoss"/>).
/// </summary>
public sealed class LinkRecovery
{
    public const double Spacing = 0.4, LostAfter = 3.5, MaxCrumbs = 400;
    /// <summary>Signal with margin over the radio's limit (−92 dBm) [dBm].</summary>
    public const double SolidRssi = -84;

    private readonly Hopper _robot;
    private readonly List<Vec2> _crumbs = new();

    private double _heardSince = double.NaN;

    public LinkRecovery(Hopper robot) => _robot = robot;

    public RecoveryState State { get; private set; }
    public int Crumbs => _crumbs.Count;
    /// <summary>Times the robot started retracing.</summary>
    public int Retraces { get; private set; }

    /// <param name="rssi">Signal of the acknowledgements [dBm] (ESP-NOW reports it with each one).</param>
    public void Tick(double time, double lastAck, double rssi)
    {
        var est = _robot.Firmware.Estimator;
        var here = new Vec2(est.Position.X, est.Position.Y);
        bool heard = time - lastAck < 0.5;
        // judged standing on the foot: up in a hop the antenna sees over things it will not see from the ground
        bool solid = heard && rssi > SolidRssi && _robot.Contact && _robot.Phase == HopPhase.Locked;
        if (!solid) _heardSince = double.NaN;
        else if (double.IsNaN(_heardSince)) _heardSince = time;
        // back in range: stop once the base has been heard with margin for a second (a lucky ack is not enough)
        if (State == RecoveryState.Retracing && (!solid || time - _heardSince < 1.0) && heard) { if (_robot.Assist.State != GoToState.Going) Next(time, here); return; }
        if (heard)
        {
            if (State == RecoveryState.Retracing) _robot.Assist.Cancel();
            State = RecoveryState.Tracking;
            if (_crumbs.Count == 0 || (_crumbs[^1] - here).Length >= Spacing)
            {
                _crumbs.Add(here);
                if (_crumbs.Count > MaxCrumbs) _crumbs.RemoveAt(0);
            }
            return;
        }
        if (_crumbs.Count == 0 || _robot.Fallen || _robot.Laser is { Busy: true } || time - lastAck < LostAfter) return; // never heard yet: nothing to go back to
        if (State == RecoveryState.Tracking)
        {
            State = RecoveryState.Retracing;
            Retraces++;
            Next(time, here);
            return;
        }
        if (State == RecoveryState.Retracing && _robot.Assist.State != GoToState.Going) Next(time, here);
    }

    /// <summary>Heads for the newest crumb that is not right here.</summary>
    private void Next(double time, Vec2 here)
    {
        while (_crumbs.Count > 0 && (_crumbs[^1] - here).Length < GoToAssist.ArriveRadius + 0.05) _crumbs.RemoveAt(_crumbs.Count - 1);
        if (_crumbs.Count == 0)
        {
            State = RecoveryState.Exhausted;
            return;
        }
        Vec2 c = _crumbs[^1];
        _crumbs.RemoveAt(_crumbs.Count - 1);
        _robot.Assist.GoTo(c, time);
    }
}
