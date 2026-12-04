using System;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Firmware;

/// <summary>Fallen: the robot tipped over on the way; righting it is the operator's call (T in the debug view).</summary>
public enum GoToState { Idle, Going, Arrived, Stuck, Fallen }

/// <summary>
/// On-board point-and-click: hop towards a point using only the robot's own pose estimate, choosing the lean of each
/// hop from the hop length it has learned from its own hops (no map, no radio). Reference: <c>onboardLean</c>, the
/// <c>hopK</c> learning in <c>Sim.step</c>, and <c>Mission.steer</c> / the stuck back-off of <c>Mission.tick</c> for a
/// single waypoint. The map-based lean choice and path planning (<c>chooseLean</c>, <c>predictHop</c>,
/// <c>Explorer.pathTo</c>) need the base station's map and come with it (M5+).
/// Reads only firmware state (estimator, hop estimate) and writes only the robot's input.
/// </summary>
public sealed class GoToAssist
{
    /// <summary>Command period [s] (reference: mission tick every 20 ms).</summary>
    public const double Period = 0.02;
    /// <summary>Arrived when the estimate is this close to the target [m].</summary>
    public const double ArriveRadius = 0.35;
    private const double DefaultHopK = 3.7;
    private const double StuckTime = 4, StuckDistance = 0.2, BackoffTime = 1.3, BackoffLean = 6 * MathUtil.Deg;
    private const int MaxBackoffs = 3;

    private readonly Hopper _robot;
    private double _lastTick = double.NegativeInfinity;
    private int _hopSeen;
    private HopperFirmware? _firmwareSeen;
    private Vec2 _progressAt;
    private double _progressT;
    private double _backoffUntil = double.NegativeInfinity;
    private Vec2 _backoffStick;

    public GoToAssist(Hopper robot) => _robot = robot;

    public GoToState State { get; private set; } = GoToState.Idle;
    public Vec2? Target { get; private set; }
    /// <summary>Learned hop length per unit sin(lean) [m].</summary>
    public double HopK { get; private set; } = DefaultHopK;
    public int Backoffs { get; private set; }
    /// <summary>Lean chosen for the current hop [rad], or null.</summary>
    public double? Lean { get; private set; }

    public void GoTo(Vec2 target, double time)
    {
        Target = target;
        State = GoToState.Going;
        Backoffs = 0;
        _progressAt = EstimatedXY();
        _progressT = time;
        _backoffUntil = double.NegativeInfinity;
    }

    /// <summary>Stops and gives the stick back to the operator.</summary>
    public void Cancel()
    {
        if (State == GoToState.Going) Release();
        State = GoToState.Idle;
        Target = null;
    }

    /// <summary>Lean for a hop of <paramref name="distance"/> metres from the learned hop length. Reference: <c>onboardLean</c>.</summary>
    public double LeanFor(double distance)
    {
        HopperParams p = _robot.Params;
        return Math.Asin(MathUtil.Clamp(distance / HopK, Math.Sin(p.LeanMin), Math.Sin(p.LeanMax)));
    }

    /// <summary>Call every physics step; works every <see cref="Period"/>.</summary>
    public void Tick(double time)
    {
        Learn();
        if (time - _lastTick < Period) return;
        _lastTick = time;
        if (State != GoToState.Going || Target is not { } target) return;
        HopperInput input = _robot.Input;
        if (_robot.Fallen)
        {
            State = GoToState.Fallen;
            Release();
            return;
        }
        Vec2 e = EstimatedXY();
        // stuck (against something): back off one hop, a few times, then give up
        if ((e - _progressAt).Length > StuckDistance)
        {
            _progressAt = e;
            _progressT = time;
        }
        if (time - _progressT > StuckTime && time >= _backoffUntil)
        {
            if (++Backoffs > MaxBackoffs)
            {
                State = GoToState.Stuck;
                Release();
                return;
            }
            Vec2 s = input.Stick;
            _backoffStick = new Vec2(-(s.X != 0 || s.Y != 0 ? s.X : 1), -s.Y);
            _backoffUntil = time + BackoffTime;
            _progressAt = e;
            _progressT = time;
        }
        input.StickWorld = null;
        // Direction and lean are chosen once per hop, on the ground. The firmware uses the lean in flight to set up the
        // touchdown, so changing it mid-air (the remaining distance shrinks) lands the robot crooked: it fell.
        bool onGround = ((IHopperSensors)_robot).FootSwitch;
        if (!onGround && Lean is not null) return;
        if (time < _backoffUntil)
        {
            input.Stick = _backoffStick;
            input.LeanAuto = Lean = BackoffLean;
            return;
        }
        Vec2 delta = target - e;
        double d = MathUtil.OrOne(delta.Length);
        if (delta.Length < ArriveRadius)
        {
            State = GoToState.Arrived;
            Release();
            return;
        }
        double yaw = _robot.Firmware.Estimator.Attitude.Yaw, c = Math.Cos(-yaw), sn = Math.Sin(-yaw);
        if (_robot.Params.AssistFacesTarget)
        {
            double ey = Math.Atan2(delta.Y, delta.X) - yaw;
            ey -= 2 * Math.PI * Math.Round(ey / (2 * Math.PI));
            double rate = _robot.Params.AssistTurnRate;
            input.YawRate = MathUtil.Clamp(3 * ey, -rate, rate);
            if (Math.Abs(ey) > _robot.Params.AssistTurnFirst)
            {
                // turn on the spot first: a sideways hop would carry the robot where the sensor has not looked
                input.Stick = new Vec2(0, 0);
                input.LeanAuto = Lean = null;
                return;
            }
        }
        input.Stick = new Vec2((c * delta.X - sn * delta.Y) / d, (sn * delta.X + c * delta.Y) / d);
        input.LeanAuto = Lean = _robot.Params.AdaptiveLean ? LeanFor(Math.Min(d, 0.95)) : null;
    }

    private void Release()
    {
        HopperInput input = _robot.Input;
        input.Stick = new Vec2(0, 0);
        input.LeanAuto = null;
        Lean = null;
        if (_robot.Params.AssistFacesTarget) input.YawRate = 0;
    }

    private Vec2 EstimatedXY()
    {
        Vec3 p = _robot.Firmware.Estimator.Position;
        return new Vec2(p.X, p.Y);
    }

    /// <summary>The robot learns its own hop length per unit sin(lean) from its estimate; only plausible hops count
    /// (one that hit a wall says nothing about the leg). Reference: <c>Sim.step</c>, <c>hopK</c>.</summary>
    private void Learn()
    {
        if (!ReferenceEquals(_firmwareSeen, _robot.Firmware))
        {
            _firmwareSeen = _robot.Firmware; // a reset starts a new firmware, counting hops from zero
            _hopSeen = 0;
        }
        if (_robot.Firmware.HopEstimate is not { } hp || hp.Count == _hopSeen) return;
        _hopSeen = hp.Count;
        double k = hp.Distance / Math.Sin(Math.Max(1e-3, hp.Lean));
        if (hp.Lean > 4 * MathUtil.Deg && hp.Distance > 0.25 && k > 2.5 && k < 6) HopK = HopK * 0.8 + 0.2 * k;
    }
}
