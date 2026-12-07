using Saltopto.Sim.Numerics;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Robots.Walkers;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Sensors;

namespace Saltopto.Sim;

/// <summary>
/// The simulated world: terrain, robots and the clock. <see cref="Step"/> advances one physics tick of
/// <see cref="Dt"/>; firmware (estimator, controller) runs every <see cref="FirmwareDivider"/> ticks, the dToF sensor
/// at its frame rate (frames go into the radio), the channel every 50 ms, the radio every 1 ms, the base station's
/// correction back down every 0.5 s, the on-board assist every 20 ms.
/// Reference: <c>class Sim</c> in reference/core.js (only the parts ported so far).
/// </summary>
public sealed class World
{
    /// <summary>Physics time step [s] (20 kHz).</summary>
    public const double Dt = 5e-5;
    /// <summary>Firmware period in physics ticks (1 kHz).</summary>
    public const int FirmwareDivider = 20;
    public const double FirmwareDt = 1e-3;

    private readonly List<Hopper> _robots = new();
    private readonly List<WalkerRobot> _walkers = new();
    // every unit in the order it was added; the creatures hunt the first and count the noises they heard
    private readonly List<IRobot> _units = new();
    private readonly List<int> _heard = new();

    public World(ITerrain terrain) => Terrain = terrain;

    public ITerrain Terrain { get; }
    /// <summary>Simulated time [s] and physics ticks so far.</summary>
    public double Time { get; private set; }
    public long Steps { get; private set; }
    public IReadOnlyList<Hopper> Robots => _robots;
    public IReadOnlyList<WalkerRobot> Walkers => _walkers;
    /// <summary>Every unit, hoppers and walkers, in the order they were added.</summary>
    public IReadOnlyList<IRobot> Units => _units;

    /// <summary>Called with every new dToF frame (the link will take them from here).</summary>
    public System.Action<Hopper, TofFrame>? TofFrameReady { get; set; }

    /// <summary>Called with every camera still when it is taken (truth side: the full picture).</summary>
    public System.Action<Hopper, CameraStill>? CameraStillTaken { get; set; }

    /// <param name="rng">The robot's own random stream (IMU noise and biases).</param>
    /// <param name="tofRng">The dToF sensor's own random stream; null = no sensor fitted.</param>
    /// <param name="cameraRng">The camera's own random stream; null = no camera fitted.</param>
    public Hopper AddHopper(HopperParams p, Rng rng, Numerics.Vec2 spawn, double yaw = System.Math.PI / 2, Rng? tofRng = null,
        Rng? cameraRng = null, Rng? laserRng = null)
    {
        var h = new Hopper(p, Terrain, rng, spawn, yaw);
        if (tofRng != null) h.Tof = new TofSensor(p.Tof, Terrain, tofRng) { CreatureHit = ThingSeen };
        if (cameraRng != null) h.Camera = new CameraSensor(p.Camera, p.Tof, Terrain, cameraRng) { CreatureSeen = ThingSeen };
        if (laserRng != null) h.Laser = new LaserLine(p.Laser, Terrain, laserRng);
        _robots.Add(h);
        AddUnit(h);
        return h;
    }

    /// <summary>A walker standing at <paramref name="spawn"/>. It runs at the firmware rate (1 kHz).</summary>
    /// <param name="rng">The walker's own random stream (IMU, joint encoders).</param>
    /// <param name="tofRng">The dToF sensor's own random stream; null = no sensor fitted.</param>
    /// <param name="cameraRng">The camera's own random stream; null = no camera fitted.</param>
    /// <param name="lidarRng">The lidar's own random stream; null = no lidar fitted.</param>
    public WalkerRobot AddWalker(WalkerParams p, Rng rng, Numerics.Vec2 spawn, double yaw = System.Math.PI / 2, Rng? tofRng = null,
        Rng? cameraRng = null, Rng? lidarRng = null)
    {
        var w = new WalkerRobot(p, Terrain, rng, spawn, yaw);
        if (lidarRng != null) w.Lidar = new Lidar(p.Lidar, Terrain, lidarRng) { CreatureHit = ThingSeen };
        if (tofRng != null) w.Tof = new TofSensor(p.Tof, Terrain, tofRng) { CreatureHit = ThingSeen };
        if (cameraRng != null) w.Camera = new CameraSensor(p.Camera, p.Tof, Terrain, cameraRng) { CreatureSeen = ThingSeen };
        _walkers.Add(w);
        AddUnit(w);
        return w;
    }

    private void AddUnit(IRobot r)
    {
        _units.Add(r);
        _heard.Add(r.Noises);
    }

    /// <summary>Fits a radio to walker <paramref name="w"/> (see the hopper's overload).</summary>
    public RadioLink FitRadio(WalkerRobot w, LinkParams p, Rng rng, Numerics.Vec2 basePosition)
    {
        w.Radio = new RadioLink(p, Terrain, rng, basePosition);
        return w.Radio;
    }

    /// <summary>Fits a radio to <paramref name="h"/> talking to a base station at <paramref name="basePosition"/>; dToF
    /// frames then go out as packets. <paramref name="rng"/> is the link's own random stream.</summary>
    public RadioLink FitRadio(Hopper h, LinkParams p, Rng rng, Numerics.Vec2 basePosition)
    {
        h.Radio = new RadioLink(p, Terrain, rng, basePosition);
        if (h.Params.RetraceOnLinkLoss) h.Recovery = new Firmware.LinkRecovery(h);
        return h.Radio;
    }

    private readonly List<Creatures.Thing> _things = new();
    private double _thingClock;
    public IReadOnlyList<Creatures.Thing> Things => _things;

    /// <summary>Puts the Thing in a big room more than 9 m from the spawn (chosen with <paramref name="rng"/>, which
    /// it keeps). Reference: the things in <c>Sim</c>'s constructor.</summary>
    /// <param name="at">Put it here instead (tests, scripted scares).</param>
    /// <param name="p">How dangerous it is (difficulty); null = the tuned defaults.</param>
    public Creatures.Thing? AddThing(Levels.BunkerLevel level, Rng rng, Vec2? at = null, Creatures.ThingParams? p = null)
    {
        // a robot reset makes a new world on the same level: reuse the Thing prims already in the terrain
        int reuse = -1, seen = 0;
        for (int i = 0; i < level.Terrain.Prims.Count && reuse < 0; i++)
            if (level.Terrain.Prims[i].Kind == "thing" && seen++ == _things.Count) reuse = i;
        if (at is Vec2 here)
        {
            var placed = new Creatures.Thing(level, here, rng, reuse, p);
            _things.Add(placed);
            return placed;
        }
        var far = new List<Levels.Room>();
        foreach (Levels.Room rm in level.Rooms)
            if (rm.Big && MathUtil.Hypot(rm.Center.X - level.Spawn.X, rm.Center.Y - level.Spawn.Y) > 9) far.Add(rm);
        // more than one Thing: prefer rooms nobody lives in yet (a small bunker may have no far room at all)
        if (_things.Count > 0)
        {
            var empty = far.FindAll(rm => !_things.Exists(t => MathUtil.Hypot(t.Position.X - rm.Center.X, t.Position.Y - rm.Center.Y) < 1));
            if (empty.Count > 0) far = empty;
        }
        if (far.Count == 0) return null;
        Levels.Room room = far[(int)System.Math.Floor(rng.NextDouble() * far.Count)];
        var th = new Creatures.Thing(level, room.Center, rng, reuse, p);
        _things.Add(th);
        return th;
    }

    /// <summary>A sensor return hit the Thing's material at <paramref name="p"/>.</summary>
    private void ThingSeen(Vec3 p)
    {
        foreach (Creatures.Thing th in _things) th.Seen(p, Time);
    }

    /// <summary>The strobe goes off (the operator's command must already have arrived): false while it recharges.
    /// A flash dazzles the Thing in range and line of sight, and the camera takes a still at once.</summary>
    public bool FireStrobe(IRobot h)
    {
        if (Time < h.StrobeReadyAt || h.Fallen) return false;
        h.StrobeReadyAt = Time + h.StrobeRecharge;
        h.StrobeFlashes++;
        Vec3 from = h.Position + new Vec3(0, 0, 0.05);
        foreach (Creatures.Thing th in _things)
            if (!th.Flash(from, h.StrobeRange, Time)) th.Light(from, 15, Time); // out of reach, the flash still shows
        h.Camera?.Rush();
        return true;
    }

    /// <summary>The walker's shotgun goes off (the operator's command must already have arrived). Each pellet flies along
    /// its line from the muzzle; one that hits a Thing within range kills it. The bang carries far, the flash lights
    /// the room (and the camera takes a still), the recoil shoves the walker back. Null when there is no shell.</summary>
    /// <returns>True if a Thing went down (truth: the operator only sees what the sensors bring back).</returns>
    public bool? FireShotgun(WalkerRobot w)
    {
        if (w.Gun is not { } gun || !w.Armed || !gun.Spend()) return null;
        ShotgunParams p = gun.Params;
        Mat3 r = Mat3.FromQuat(w.Attitude);
        Vec3 muzzle = w.Position + r * p.Muzzle;
        Vec3 axis = r * Vec3.UnitX;
        bool killed = false;
        foreach (Vec3 db in gun.PelletDirections())
        {
            Vec3 d = r * db;
            if (Terrain.RayAll(muzzle, d, p.Range, null) is not { } hit || hit.Material != Levels.Materials.Unknown) continue;
            Vec3 at = muzzle + d * hit.T;
            foreach (Creatures.Thing th in _things)
                if (!th.Dead && MathUtil.Hypot(th.Position.X - at.X, th.Position.Y - at.Y) < Creatures.Thing.Radius + 0.1)
                {
                    th.Kill();
                    killed = true;
                }
        }
        foreach (Creatures.Thing th in _things)
        {
            th.Hear(muzzle, Time, p.HeardRange);
            th.Light(muzzle, 15, Time);
        }
        double m = w.Params.Body.BodyMass;
        Vec3 size = w.Params.Body.BodySize;
        double iy = m / 12 * (size.X * size.X + size.Z * size.Z);
        // the tube sits above the centre of mass: the kick also pitches the nose up
        w.Kick(axis * (-p.Recoil / m), r * new Vec3(0, -p.Recoil * p.Muzzle.Z / iy, 0));
        w.Camera?.Rush();
        return killed;
    }

    /// <summary>Downlink period of the base station's correction [s]. Reference: <c>smUplinkPeriod</c>.</summary>
    public const double CorrectionPeriod = 0.5;

    public void Step()
    {
        bool tick = Steps % FirmwareDivider == 0;
        var clock = new StepClock(Time, tick, tick, FirmwareDt, FirmwareDt);
        foreach (Hopper h in _robots) h.Step(Dt, h.Input, clock);
        if (tick) foreach (WalkerRobot w in _walkers) w.Step(Time);
        Time += Dt;
        Steps++;
        if (_things.Count > 0 && _units.Count > 0 && Time - _thingClock >= 0.05)
        {
            _thingClock = Time;
            IRobot prey = _units[0]; // VS1: one robot to hunt
            if (prey.Noises != _heard[0])
            {
                _heard[0] = prey.Noises;
                foreach (Creatures.Thing th in _things) th.Hear(prey.Position, Time);
            }
            foreach (Creatures.Thing th in _things) th.Update(0.05, Time, prey);
        }
        foreach (Hopper h in _robots)
        {
            if (h.Tof is { } tof && Time - h.TofLastTime >= tof.Period)
            {
                h.TofLastTime = Time;
                var est = h.Firmware.Estimator;
                TofFrame f = tof.Capture(Time, new TofPose(h.Position, h.Attitude, h.Velocity, h.AngularVelocity),
                    est.Position, est.Attitude, est.Gyro.Length);
                TofFrameReady?.Invoke(h, f);
                h.Radio?.Push(f.ToPacket(h.ResetCount, h.AppliedCorrection, est.StanceFoot));
            }
            if (tick && h.Camera is { } cam) ScheduleCamera(h, cam);
            while (h.CameraOut.Count > 0 && Time >= h.CameraOut[0].Ready)
            {
                h.Radio?.Push(h.CameraOut[0].Packet);
                h.CameraOut.RemoveAt(0);
            }
            if (h.Radio is { } radio)
            {
                if (Time - h.ChannelLastTime >= 0.05)
                {
                    h.ChannelLastTime = Time;
                    radio.UpdateChannel(Time, h.Position);
                }
                if (tick) radio.Process(Time);
            }
            if (tick && h.Recovery is { } rec && h.Radio is { } rl) rec.Tick(Time, rl.LastAckTime, rl.Rssi);
            h.Assist.Tick(Time);
            if (tick && h.Laser is { Busy: true } laser && laser.Tick(Time, h, h.Input) is { } lp)
            {
                Queue(h, Time + laser.Stats.Processing + lp.Readout, lp);
                foreach (Creatures.Thing th in _things) th.Light(h.Position, 8, Time);
            }
            if (h.Radio is { CorrectionSource: { } source } link && Time - h.CorrectionLastTime >= CorrectionPeriod)
            {
                // the base station's current correction, as state (idempotent: a lost packet just waits for the next)
                h.CorrectionLastTime = Time;
                MapCorrection m = source(), a = h.AppliedCorrection ?? MapCorrection.Zero;
                bool changed = (m.Translation - a.Translation).Length > 0.01 || System.Math.Abs(m.Theta - a.Theta) > 0.2 * MathUtil.Deg;
                if (changed && link.SendCorrection()) h.ReceiveCorrection(m);
            }
        }
        foreach (WalkerRobot w in _walkers) SenseWalker(w, tick);
    }

    /// <summary>The walker's dToF frames, camera stills, radio and the base station's correction (as for a hopper,
    /// without the laser, the assist and the link recovery).</summary>
    private void SenseWalker(WalkerRobot w, bool tick)
    {
        WalkerEstimator est = w.Estimator;
        if (w.Tof is { } tof && Time - w.TofLastTime >= tof.Period)
        {
            w.TofLastTime = Time;
            TofFrame f = tof.Capture(Time, new TofPose(w.Position, w.Attitude, w.Velocity, w.AngularVelocity),
                est.Position, est.Attitude, est.Gyro.Length);
            w.Radio?.Push(f.ToPacket(w.ResetCount, w.AppliedCorrection, null, System.Linq.Enumerable.ToArray(w.EncoderFeet), w.StanceMask));
        }
        if (tick && w.Lidar is { } lidar && w.Armed && lidar.Tick(Time, w.Position, w.Attitude))
        {
            var (age, head, fast, range) = lidar.TakeWindow(Time);
            w.Radio?.Push(new LidarPacket
            {
                Time = Time, Sequence = lidar.Packets, Age = age, Head = head, Fast = fast, Range = range,
                MountPosition = lidar.Params.Position, Tilt = lidar.Params.Tilt, EstimatedPosition = est.Position,
                EstimatedAttitude = est.Attitude, EstimatedVelocity = est.Velocity, Gyro = est.Gyro, ResetCount = w.ResetCount,
                AppliedCorrection = w.AppliedCorrection,
            });
        }
        if (tick && w.Camera is { } cam) ScheduleCamera(w, cam);
        while (w.CameraOut.Count > 0 && Time >= w.CameraOut[0].Ready)
        {
            w.Radio?.Push(w.CameraOut[0].Packet);
            w.CameraOut.RemoveAt(0);
        }
        if (w.Radio is { } radio)
        {
            if (Time - w.ChannelLastTime >= 0.05)
            {
                w.ChannelLastTime = Time;
                radio.UpdateChannel(Time, w.Position);
            }
            if (tick) radio.Process(Time);
        }
        if (w.Radio is { CorrectionSource: { } source } link && Time - w.CorrectionLastTime >= CorrectionPeriod)
        {
            w.CorrectionLastTime = Time;
            MapCorrection m = source(), a = w.AppliedCorrection ?? MapCorrection.Zero;
            bool changed = (m.Translation - a.Translation).Length > 0.01 || System.Math.Abs(m.Theta - a.Theta) > 0.2 * MathUtil.Deg;
            if (changed && link.SendCorrection()) w.ReceiveCorrection(m);
        }
    }

    /// <summary>The walker's stills: one per period whenever the expected blur allows (it walks smoothly; no apex).</summary>
    private void ScheduleCamera(WalkerRobot w, CameraSensor cam)
    {
        CameraParams p = cam.Params;
        WalkerEstimator est = w.Estimator;
        bool due = Time >= cam.BusyUntil && Time - cam.LastTime >= p.Period;
        if (!due || w.Tof?.Last is null || w.Fallen) return;
        if (cam.ExpectedBlur(est.Gyro.Length) >= p.MaxBlur) return;
        CameraStill s = cam.Capture(Time, new TofPose(w.Position, w.Attitude, w.Velocity, w.AngularVelocity), false,
            w.HeightAboveFeet ?? w.Params.Body.StandHeight);
        if (s.Led) foreach (Creatures.Thing th in _things) th.Light(w.Position, LedParams.Of(cam.Params).SeenRange, Time);
        var packet = new CameraPacket
        {
            Time = Time, Sequence = cam.Captures, ThumbWidth = CameraStill.ThumbWidth, ThumbHeight = CameraStill.ThumbHeight,
            Thumb = s.Thumb, TilesX = s.TilesX, TilesY = s.TilesY, Labels = s.Labels, Confidence = s.Confidence, Gain = s.Gain,
            Led = s.Led, BlurPx = s.BlurPx, HorizontalFov = p.HorizontalFov, Readout = p.Readout, AtApex = false,
            MountPosition = w.Params.Tof.Position, Depression = w.Params.Tof.Depression, EstimatedPosition = est.Position,
            EstimatedAttitude = est.Attitude, Gyro = est.Gyro, ResetCount = w.ResetCount, AppliedCorrection = w.AppliedCorrection,
        };
        Queue(w.CameraOut, Time + s.Timing.Total, packet);
    }

    /// <summary>The ESP32 times its stills itself (checked every firmware tick): one per period, at the top of a hop
    /// (nearly still for a moment and ~1 m up, looking down) or standing, never while it would blur. While a still is
    /// due during hopping, the firmware pauses the scan spin around the apex. Reference: <c>Sim.step</c>, photos.</summary>
    private void ScheduleCamera(Hopper h, CameraSensor cam)
    {
        CameraParams p = cam.Params;
        var est = h.Firmware.Estimator;
        bool due = Time >= cam.BusyUntil && Time - cam.LastTime >= p.Period && h.Laser is not { Busy: true };
        bool hopping = h.Firmware.Chaining || h.Input.Scan || h.Input.Jump || h.Input.SpinContinuous;
        h.Input.CameraDue = due && hopping && p.SpinPause && p.When != CameraWhen.Stance;
        if (!due || h.Tof?.Last is null) return;
        double blur = cam.ExpectedBlur(est.Gyro.Length);
        bool apex = p.When != CameraWhen.Stance && h.Phase == Firmware.HopPhase.Flight && System.Math.Abs(est.Velocity.Z) < 0.3
            && MathUtil.Hypot(est.Velocity.X, est.Velocity.Y) < 0.8;
        bool stand = (p.When == CameraWhen.Stance || (p.When == CameraWhen.Both && !hopping)) && h.Contact && h.Phase == Firmware.HopPhase.Locked;
        if (!(apex || stand) || blur >= p.MaxBlur) return;
        CameraStill s = cam.Capture(Time, new TofPose(h.Position, h.Attitude, h.Velocity, h.AngularVelocity), h.Phase == Firmware.HopPhase.Flight,
            h.Position.Z - est.LastFootZ);
        CameraStillTaken?.Invoke(h, s);
        if (s.Led) foreach (Creatures.Thing th in _things) th.Light(h.Position, LedParams.Of(cam.Params).SeenRange, Time);
        var packet = new CameraPacket
        {
            Time = Time, Sequence = cam.Captures, ThumbWidth = CameraStill.ThumbWidth, ThumbHeight = CameraStill.ThumbHeight,
            Thumb = s.Thumb, TilesX = s.TilesX, TilesY = s.TilesY, Labels = s.Labels, Confidence = s.Confidence, Gain = s.Gain,
            Led = s.Led, BlurPx = s.BlurPx, HorizontalFov = p.HorizontalFov, Readout = p.Readout, AtApex = s.AtApex,
            MountPosition = h.Params.Tof.Position, Depression = h.Params.Tof.Depression, EstimatedPosition = est.Position,
            EstimatedAttitude = est.Attitude, Gyro = est.Gyro, ResetCount = h.ResetCount, AppliedCorrection = h.AppliedCorrection,
        };
        double ready = Time + s.Timing.Total;
        Queue(h, ready, packet);
    }

    /// <summary>A camera or laser packet leaves the ESP32 at <paramref name="ready"/> (kept in time order).</summary>
    private static void Queue(Hopper h, double ready, Packet packet) => Queue(h.CameraOut, ready, packet);

    private static void Queue(List<(double Ready, Packet Packet)> outbox, double ready, Packet packet)
    {
        int i = outbox.Count;
        while (i > 0 && outbox[i - 1].Ready > ready) i--;
        outbox.Insert(i, (ready, packet));
    }

    /// <summary>The operator starts a laser sweep (the command must already have arrived): the go-to assist stops.
    /// Returns its expected duration [s], or null without a laser or while it sweeps.</summary>
    public double? StartLaser(Hopper h)
    {
        if (h.Laser is not { Busy: false } laser || h.Fallen) return null;
        h.Assist.Cancel();
        return laser.Start(Time, h.Firmware.Estimator.Attitude);
    }

    /// <summary>Runs whole ticks for (about) <paramref name="seconds"/> of simulated time.</summary>
    public void Run(double seconds)
    {
        long n = (long)Numerics.MathUtil.JsRound(seconds / Dt);
        for (long i = 0; i < n; i++) Step();
    }
}
