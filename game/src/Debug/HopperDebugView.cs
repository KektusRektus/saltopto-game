using Godot;
using System.Collections.Generic;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Robots.Walkers;
using Saltopto.Sim.Sensors;

namespace Saltopto.Game.Debug;

/// <summary>
/// Debug "truth" view of one unit (a hopper, or with <c>walker</c> the quadruped) driven by the simulation: body, props (glow = thrust), leg and foot (green on the
/// ground), heading marker, the dToF points of the last seconds (placed with the robot's own pose estimate, coloured by
/// range), and a telemetry line. The robot's radio carries the frames to a base station whose map (built from packets
/// only, see <see cref="BaseMapView"/>) is drawn too, and whose pose correction goes back to the robot.
/// Keyboard: WASD / arrows hop relative to the camera, Space hop in place, Q / E turn, Shift gentle, T reset, P pause,
/// M slow motion, V dToF points, B base station map (points / surface / both / off). Right click on the floor: hop
/// there (on-board assist). Not what the player sees.
/// Walker: W / S forward and back, A / D sideways, Q / E turn, Shift slow (crawl speed), G gait (auto, crawl, trot),
/// H sit up (looks over things), Space held: rear up against a wall or box, K twice: fire the shotgun.
/// </summary>
public partial class HopperDebugView : Node3D
{
    private const int RngSeed = 4242;
    private const int TofRngSeed = 5150;
    private const int LinkRngSeed = 777;
    private const int CameraRngSeed = 6060;
    private const int ThingRngSeed = 1313;
    private const int LaserRngSeed = 3030;
    private const int LidarRngSeed = 8080;
    private readonly LaserCloudView _laserView = new();
    public LaserCloudView LaserView => _laserView;
    private MultiMeshInstance3D _movers = null!;
    /// <summary>Returns from moving things on the map (base station's motion detector).</summary>
    public static readonly Color MovingColour = new("#ff1f3d");

    /// <summary>Moving returns of the last 2.5 s, shrinking as they age.</summary>
    private void UpdateMovers()
    {
        MultiMesh mm = _movers.Multimesh;
        var list = _station.Moving;
        int n = 0;
        for (int i = list.Count - 1; i >= 0 && n < mm.InstanceCount; i--, n++)
        {
            float k = 1f - (float)((_world.Time - list[i].Time) / BaseStation.MovingMemory);
            mm.SetInstanceTransform(n, new Transform3D(Basis.Identity.Scaled(Vector3.One * Mathf.Clamp(0.3f + k, 0.3f, 1.3f)), SimConvert.ToGodot(list[i].Point)));
        }
        mm.VisibleInstanceCount = n;
    }
    /// <summary>Drop a model scene here to replace the placeholder (origin on the floor, facing +Z).</summary>
    private const string ThingModelPath = "res://models/thing.tscn";
    private readonly List<Node3D> _thingViews = new();
    /// <summary>Frames of dToF points kept on screen (15 Hz: 3 s).</summary>
    private const int CloudFrames = 45;
    private const int MaxStepsPerFrame = 4000;

    private readonly BunkerLevel _level;
    private readonly Camera3D _camera;
    private World _world = null!;
    private Hopper? _hopper;
    private WalkerRobot? _walker;
    private IRobot _unit = null!;
    private readonly bool _walkerUnit;
    private WalkerGait _walkerGait = WalkerGait.Auto;
    private bool _sitUp;
    private readonly MeshInstance3D[] _walkerSegments = new MeshInstance3D[8];
    private readonly StandardMaterial3D[] _walkerLegMats = new StandardMaterial3D[4];
    private readonly List<Node3D> _truthNodes = new();
    private RadioLink _link = null!;
    private BaseStation _station = null!;
    private BaseMapView? _mapView;
    private double _accumulator;
    private int _tourLeg;
    private double _tourNext;
    private bool _paused;

    private Node3D _body = null!;
    private MeshInstance3D _leg = null!;
    private MeshInstance3D _foot = null!;
    private readonly StandardMaterial3D _footMaterial = new() { AlbedoColor = Colors.Gray };
    private StandardMaterial3D[] _propMaterials = [];
    private Label _hud = null!;
    private MultiMeshInstance3D _cloud = null!;
    private readonly Queue<List<(Vec3 Point, double Range)>> _frames = new();
    private double _lastFrameAt = -9;
    private bool _cloudDirty;
    private MeshInstance3D _targetMarker = null!;
    private readonly List<MeshInstance3D> _relayMarkers = new();
    private static readonly StandardMaterial3D RelayMaterial = new() { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = new Color("#9ad8ff") };
    private readonly StandardMaterial3D _targetMaterial = new() { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = new Color("#3fc6ff") };

    /// <summary>The running session (replaced on reset: read these every frame, do not keep them).</summary>
    public World World => _world;
    /// <summary>The hopper (null when the walker went in).</summary>
    public Hopper? Robot => _hopper;
    /// <summary>The walker (null when the hopper went in).</summary>
    public WalkerRobot? Walker => _walker;
    /// <summary>Whichever unit went in.</summary>
    public IRobot Unit => _unit;
    public RadioLink Link => _link;
    /// <summary>The first Thing (debug panel); all of them are in <see cref="Things"/>.</summary>
    public Saltopto.Sim.Creatures.Thing? Thing => _world.Things.Count > 0 ? _world.Things[0] : null;
    public IReadOnlyList<Saltopto.Sim.Creatures.Thing> Things => _world.Things;
    public Saltopto.Sim.Missions.Mission Mission => _mission;
    private Saltopto.Sim.Missions.Mission _mission = null!;
    private double _missionClock;
    private MeshInstance3D? _cabinetView;

    /// <summary>Checks the mission twice a second (simulated time) against what the base station has.</summary>
    private void UpdateMission()
    {
        if (_world.Time - _missionClock < 0.5) return;
        _missionClock = _world.Time;
        var was = _mission.Result;
        _mission.Update(_world.Time, _unit, _world.Things,
            new Saltopto.Sim.Missions.MissionEvidence(_station.Map.FloorArea(), _station.Laser.CountIn, _station.Map.CountIn));
        if (was == Saltopto.Sim.Missions.MissionResult.Running && _mission.Result != was) _paused = true;
    }

    /// <summary>The cabinet in the truth view (the level's meshes were built before the mission placed it).</summary>
    private void UpdateCabinet()
    {
        if (_cabinetView is null)
        {
            Vec3 s = Saltopto.Sim.Missions.Mission.CabinetSize;
            _cabinetView = new MeshInstance3D
            {
                Name = "Cabinet",
                Mesh = new BoxMesh { Size = new Vector3((float)s.X, (float)s.Z, (float)s.Y) },
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.25f, 0.32f, 0.28f), Roughness = 0.7f },
            };
            AddChild(_cabinetView);
        }
        Prim? cab = null;
        foreach (Prim p in _level.Terrain.Prims) if (p.Kind == "cabinet") cab = p;
        if (cab is null) return;
        _cabinetView.Position = SimConvert.ToGodot(cab.Center);
        _cabinetView.Basis = new Basis(Vector3.Up, (float)System.Math.Atan2(cab.Rotation.M10, cab.Rotation.M00));
        _cabinetView.Visible = _truthShown;
    }
    public BaseStation Station => _station;
    public bool Paused
    {
        get => _paused;
        set => _paused = value;
    }

    /// <summary>Simulated seconds per real second (debug: M toggles 0.1, the terminal's debug panel sets others).</summary>
    public double TimeScale { get; set; } = 1.0;

    /// <summary>Puts a new robot at the start (T).</summary>
    public void Reset() => ResetRobot();

    /// <summary>Whether the debug telemetry line is drawn (the terminal has its own).</summary>
    public bool HudVisible
    {
        get => _hudVisible;
        set { _hudVisible = value; if (_hud != null) _hud.Visible = value; }
    }
    private bool _hudVisible = true;

    /// <summary>The base station's map view.</summary>
    public BaseMapView? MapView => _mapView;

    /// <summary>Whether the keyboard drives the robot (false: the keys belong to the free camera).</summary>
    public bool Controlled { get; set; } = true;

    /// <summary>The node that follows the robot's body (for the camera).</summary>
    public Node3D Body => _body;

    /// <summary>The robot where the base station believes it is (same frame as the map).</summary>
    public Node3D? MapRobot => _mapView?.Robot;

    /// <summary>Whether the true robot is drawn (false: only what the base station knows).</summary>
    public bool TruthShown
    {
        get => _truthShown;
        set
        {
            _truthShown = value;
            if (_body is null) return;
            foreach (Node3D n in _truthNodes) n.Visible = value;
        }
    }
    private bool _truthShown = true;

    private readonly Saltopto.Sim.Play.Difficulty _difficulty;

    /// <param name="walker">Send the walker in instead of the hopper.</param>
    public HopperDebugView(BunkerLevel level, Camera3D camera, Saltopto.Sim.Play.Difficulty? difficulty = null, bool walker = false)
    {
        _level = level;
        _walkerUnit = walker;
        _difficulty = difficulty ?? Saltopto.Sim.Play.Difficulty.Normal;
        _camera = camera;
        Name = "Hopper";
    }

    // Godot needs a parameterless constructor for scripts; this view is only created from code.
    public HopperDebugView() : this(null!, null!) { }

    public override void _Ready()
    {
        ResetRobot();
        BuildVisuals();
        _mapView = new BaseMapView(_station);
        AddChild(_mapView);
        if (System.Array.IndexOf(OS.GetCmdlineUserArgs(), "--demo-map") >= 0) _mapView.SetMode(BaseMapView.Mode.Both);
        var ui = new CanvasLayer();
        _hud = new Label { AnchorTop = 1, AnchorBottom = 1, OffsetTop = -106, OffsetLeft = 12 };
        _hud.AddThemeColorOverride("font_color", Colors.White);
        _hud.AddThemeColorOverride("font_outline_color", Colors.Black);
        _hud.AddThemeConstantOverride("outline_size", 4);
        _hud.Visible = _hudVisible;
        ui.AddChild(_hud);
        AddChild(ui);
        UpdateVisuals();
    }

    private void ResetRobot()
    {
        _world = new World(_level.Terrain);
        // radio to the way in, where the operator's base station sits; the base maps from packets only and its
        // correction goes back over the same radio
        if (_walkerUnit)
        {
            _hopper = null;
            _walker = _world.AddWalker(new WalkerParams(), new Rng(RngSeed), _level.Spawn, tofRng: new Rng(TofRngSeed), cameraRng: new Rng(CameraRngSeed),
                lidarRng: new Rng(LidarRngSeed));
            _unit = _walker;
            _link = _world.FitRadio(_walker, new LinkParams { MaxRelays = 8 }, new Rng(LinkRngSeed), _level.Base);
            _sitUp = false;
        }
        else
        {
            _walker = null;
            _hopper = _world.AddHopper(new HopperParams { AssistFacesTarget = true, RetraceOnLinkLoss = true }, new Rng(RngSeed), _level.Spawn, tofRng: new Rng(TofRngSeed),
                cameraRng: new Rng(CameraRngSeed), laserRng: new Rng(LaserRngSeed));
            _unit = _hopper;
            _link = _world.FitRadio(_hopper, new LinkParams(), new Rng(LinkRngSeed), _level.Base);
        }
        _station = new BaseStation(new BaseStationParams { DisplayEveryBatches = 1, StanceFloor = true, SpinScan = true, PoseGraph = true, DetectMotion = true },
            new MapBounds(_level.Terrain.Origin, _level.Terrain.Size)); // the site's size is known to the operator
        // the live dToF points are what reached the base (placed with its correction): no link, no points
        _link.Delivered = (p, t) =>
        {
            _station.Receive(p, t);
            if (p is not TofPacket tp) return;
            PlacedFrame g = _station.Matcher.Correct(tp);
            _frames.Enqueue(Mapper.FramePoints(tp, g.Position, g.Attitude));
            while (_frames.Count > CloudFrames) _frames.Dequeue();
            _lastFrameAt = _world.Time;
            _cloudDirty = true;
        };
        var thingRng = new Rng(ThingRngSeed);
        for (int i = 0; i < _difficulty.Things; i++) _world.AddThing(_level, thingRng, p: _difficulty.Thing);
        _paused = false;
        _spinUntil = 0;
        _mission = new Saltopto.Sim.Missions.Mission(_level, new Rng(_level.Seed * 31 + 5), laser: _hopper?.Laser is not null || _walker?.Lidar is not null,
            scanner: _walker is not null ? "lidar" : "laser");
        _missionClock = 0;
        UpdateCabinet();
        _laserView.Attach(_station);
        _link.CorrectionSource = () => _station.Correction;
        _mapView?.Attach(_station);
        foreach (MeshInstance3D m in _relayMarkers) m.QueueFree();
        _relayMarkers.Clear();
        _tourLeg = 0;
        _tourNext = 0;
        _frames.Clear();
        _cloudDirty = true;
        _accumulator = 0;
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (!Controlled) return;
        if (e is InputEventMouseButton { Pressed: true, ButtonIndex: MouseButton.Right } click)
        {
            PickTarget(click.Position);
            GetViewport().SetInputAsHandled();
            return;
        }
        if (e is not InputEventKey { Pressed: true, Echo: false } key) return;
        switch (key.Keycode)
        {
            case Key.T: ResetRobot(); break;
            case Key.X: DropRelay(); break;
            case Key.L: FireStrobe(); break;
            case Key.Z: LaserSweep(); break;
            case Key.C: ScanSpin(); break;
            case Key.P: _paused = !_paused; break;
            case Key.M: TimeScale = TimeScale == 1.0 ? 0.1 : 1.0; break;
            case Key.V: _cloud.Visible = !_cloud.Visible; break;
            case Key.B: _mapView?.NextMode(); break;
            case Key.G when _walker is not null:
                _walkerGait = _walkerGait switch { WalkerGait.Auto => WalkerGait.Crawl, WalkerGait.Crawl => WalkerGait.Trot, _ => WalkerGait.Auto };
                CommandReport = $"Gait: {_walkerGait.ToString().ToLowerInvariant()}";
                break;
            case Key.K when _walker is not null:
                FireShotgun();
                break;
            case Key.H when _walker is not null:
                _sitUp = !_sitUp;
                CommandReport = _sitUp ? "Sitting up: looking over" : "Standing";
                break;
            default: return;
        }
        GetViewport().SetInputAsHandled();
    }

    /// <summary>What the last relay command did (for the terminal's status line).</summary>
    public string? CommandReport { get; set; }

    /// <summary>X: the operator tells the robot to drop a relay where it stands (a command over the radio). The base
    /// marks it where it believes the robot is.</summary>
    public void DropRelay()
    {
        if (_link.RelaysLeft <= 0) { CommandReport = "No relays left on the unit"; return; }
        if (!_link.SendCommand()) { CommandReport = "Relay command lost: no link, try again"; return; }
        _link.DropRelay(_unit.Position);
        Vec3 at = _station.LastFrame?.Position ?? _unit.Position;
        var marker = new MeshInstance3D
        {
            Name = "Relay",
            Mesh = new CylinderMesh { TopRadius = 0.0f, BottomRadius = 0.06f, Height = 0.16f, RadialSegments = 4 },
            MaterialOverride = RelayMaterial,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
            Position = SimConvert.ToGodot(new Vec2(at.X, at.Y), (_station.Map.FloorZ ?? at.Z - 0.1) + 0.08),
        };
        AddChild(marker);
        _relayMarkers.Add(marker);
        CommandReport = $"Relay {_link.Relays.Count} dropped, {_link.RelaysLeft} left";
    }

    private double _spinUntil;
    /// <summary>Turn rate of a scan spin [rad/s]: the hopper hops round, the walker turns on the spot.</summary>
    private double SpinRate => _walker is { } w ? w.Body.Params.MaxTurn : 1.5;

    /// <summary>C: one slow turn on the spot (a command over the radio). Back at a known place it removes the drift.</summary>
    public void ScanSpin()
    {
        if (_hopper?.Laser is { Busy: true }) { CommandReport = "Laser sweep running"; return; }
        if (!_link.SendCommand()) { CommandReport = "Spin command lost: no link"; return; }
        _hopper?.Assist.Cancel();
        _spinUntil = _world.Time + 2 * System.Math.PI / SpinRate;
        CommandReport = "Scan spin";
    }

    /// <summary>Z: starts a laser sweep (a command over the radio); Z again during a sweep stops it.</summary>
    public void LaserSweep()
    {
        if (_hopper?.Laser is not { } laser) { CommandReport = "No laser fitted"; return; }
        if (!_link.SendCommand()) { CommandReport = "Laser command lost: no link"; return; }
        if (laser.Busy)
        {
            laser.Stop(_hopper.Input);
            CommandReport = "Laser sweep stopped";
            return;
        }
        CommandReport = _world.StartLaser(_hopper) is double t ? $"Laser sweep: about {t:F0} s, hold still" : "Laser cannot start (fallen?)";
    }

    /// <summary>L: the strobe goes off (a command over the radio, then the capacitor recharges).</summary>
    public void FireStrobe()
    {
        if (_world.Time < _unit.StrobeReadyAt) { CommandReport = $"Strobe charging, {_unit.StrobeReadyAt - _world.Time:F0} s"; return; }
        if (!_link.SendCommand()) { CommandReport = "Strobe command lost: no link"; return; }
        CommandReport = _world.FireStrobe(_unit) ? "Strobe fired" : "Strobe did not fire";
    }

    private double _gunArmedUntil = -1;

    /// <summary>K: the first press arms the shotgun (3 s), the second fires it (a command over the radio).</summary>
    public void FireShotgun()
    {
        if (_walker?.Gun is not { } gun) { CommandReport = "No gun fitted"; return; }
        if (!gun.Loaded) { CommandReport = "Shotgun: no shells left"; return; }
        if (_world.Time > _gunArmedUntil)
        {
            _gunArmedUntil = _world.Time + 3;
            CommandReport = "Shotgun armed: K again within 3 s to fire";
            return;
        }
        _gunArmedUntil = -1;
        if (!_link.SendCommand()) { CommandReport = "Fire command lost: no link. Still armed? Press K twice"; return; }
        CommandReport = _world.FireShotgun(_walker) is null ? "Shotgun did not fire" : "Shot fired. No shells left";
    }

    /// <summary>The Things in the truth view only: a placeholder (or game/models/thing.tscn) where each really is.</summary>
    private void UpdateThing()
    {
        for (int i = 0; i < _thingViews.Count; i++) _thingViews[i].Visible = i < _world.Things.Count && _truthShown;
        for (int i = 0; i < _world.Things.Count; i++) UpdateThing(_world.Things[i], i);
    }

    private void UpdateThing(Saltopto.Sim.Creatures.Thing thing, int index)
    {
        if (index >= _thingViews.Count)
        {
            Node3D _thingView;
            if (ResourceLoader.Exists(ThingModelPath) && GD.Load<PackedScene>(ThingModelPath) is { } scene) _thingView = scene.Instantiate<Node3D>();
            else
                _thingView = new MeshInstance3D
                {
                    Name = "ThingPlaceholder",
                    Mesh = new CapsuleMesh { Radius = (float)Saltopto.Sim.Creatures.Thing.Radius, Height = (float)Saltopto.Sim.Creatures.Thing.Height },
                    MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.05f, 0.04f, 0.04f), Roughness = 1 },
                };
            AddChild(_thingView);
            _thingViews.Add(_thingView);
        }
        Node3D view = _thingViews[index];
        view.Visible = _truthShown;
        Vec3 p = thing.Position;
        if (thing.Dead)
        {
            // shot: lying on the floor
            view.Position = SimConvert.ToGodot(new Vec2(p.X, p.Y), Saltopto.Sim.Creatures.Thing.Radius);
            view.Rotation = new Vector3(Mathf.Pi / 2, view.Rotation.Y, 0);
            return;
        }
        // the placeholder capsule is centred; a model scene stands on the floor
        view.Position = SimConvert.ToGodot(new Vec2(p.X, p.Y), view.Name.ToString().StartsWith("ThingPlaceholder") ? p.Z : 0);
        Vec3 to = _unit.Position - p;
        view.Rotation = new Vector3(0, Mathf.Atan2((float)to.X, (float)-to.Y), 0);
    }

    /// <summary>Right click: cast the mouse ray into the simulated level (Godot has no colliders here) and send the
    /// robot there.</summary>
    private void PickTarget(Vector2 mouse)
    {
        if (_hopper is null) { CommandReport = "The walker has no go-to assist: drive it with WASD"; return; }
        Vec3 from = SimConvert.ToSim(_camera.ProjectRayOrigin(mouse));
        Vec3 dir = SimConvert.ToSim(_camera.ProjectRayNormal(mouse)).Normalized();
        // On the base station's map first: the robot's estimate lives in the map's frame, so a target picked on the
        // map is where the operator meant. The true level only when the map has nothing along the ray.
        Vec3? p = PickOnMap(from, dir);
        if (p is null && _truthShown && _world.Terrain.RayAll(from, dir, 60, null) is { } hit) p = from + dir * hit.T;
        if (p is Vec3 q) _hopper.Assist.GoTo(new Vec2(q.X, q.Y), _world.Time);
    }

    /// <summary>First occupied map cell along the ray (marching 2 cm steps, read-only queries).</summary>
    private Vec3? PickOnMap(Vec3 from, Vec3 dir)
    {
        Mapper map = _station.Map;
        if (map.Count == 0) return null;
        for (double t = 0.05; t < 30; t += 0.02)
            if (map.Nearest(from + dir * t, 0.04, out Vec3 at) >= 0) return at;
        return null;
    }

    public override void _PhysicsProcess(double delta)
    {
        ReadKeyboard();
        if (!_paused)
        {
            _accumulator += delta * TimeScale;
            int steps = 0;
            while (_accumulator >= World.Dt && steps < MaxStepsPerFrame)
            {
                _world.Step();
                _accumulator -= World.Dt;
                steps++;
            }
            if (steps == MaxStepsPerFrame) _accumulator = 0; // too slow: drop time rather than spiral
        }
        UpdateVisuals();
    }

    private void ReadKeyboard()
    {
        if (_walker is { } walker) { ReadWalkerKeys(walker); return; }
        if (_hopper is null) return;
        HopperInput input = _hopper.Input;
        // retracing after a link loss: the unit steers itself (and the operator's keys would not reach it anyway)
        if (_hopper.Recovery is { State: Saltopto.Sim.Firmware.RecoveryState.Retracing }) return;
        if (_world.Time < _spinUntil)
        {
            // a scan spin: one slow turn on the spot (the base registers it against its anchors)
            input.Stick = new Vec2(0, 0);
            input.StickWorld = null;
            input.Jump = false;
            input.YawRate = 1.5;
            return;
        }
        if (_spinUntil > 0) { input.YawRate = 0; _spinUntil = 0; }
        // `godot -- --demo-hop`: hop forward without a keyboard (screenshots, smoke runs).
        string[] args = OS.GetCmdlineUserArgs();
        if (System.Array.IndexOf(args, "--demo-hop") >= 0)
        {
            input.StickWorld = _world.Time > 1 ? new Vec2(0, 0.6) : new Vec2(0, 0);
            return;
        }
        // `godot -- --demo-goto`: after a second, send the robot 1.5 m north into open floor (as a right click would).
        if (System.Array.IndexOf(args, "--demo-goto") >= 0)
        {
            if (_world.Time > 1 && _hopper.Assist.State == GoToState.Idle)
                _hopper.Assist.GoTo(new Vec2(_level.Spawn.X, _level.Spawn.Y + 1.5), _world.Time);
            return;
        }
        // `godot -- --demo-map`: a tour of the start room (screenshots of the base station's map).
        if (System.Array.IndexOf(args, "--demo-map") >= 0)
        {
            Vec2[] tour = { new(0, 1.5), new(1.0, 1.5), new(0, 0) };
            // a pause after each arrival: chaining hops straight into a new leg can tip the robot (DECISIONS.md, open)
            if (_hopper.Assist.State == GoToState.Going) _tourNext = _world.Time + 1.5;
            else if (_world.Time > 1 && _world.Time >= _tourNext && _tourLeg < tour.Length)
                _hopper.Assist.GoTo(_level.Spawn + tour[_tourLeg++], _world.Time);
            return;
        }
        if (!Controlled)
        {
            input.StickWorld = new Vec2(0, 0);
            input.Jump = false;
            input.YawRate = 0;
            return;
        }
        bool manual = Pressed(Key.W, Key.Up) || Pressed(Key.S, Key.Down) || Pressed(Key.A, Key.Left) || Pressed(Key.D, Key.Right)
                      || Input.IsKeyPressed(Key.Space) || Input.IsKeyPressed(Key.Q) || Input.IsKeyPressed(Key.E);
        if (_hopper.Assist.State == GoToState.Going)
        {
            if (!manual) return; // the assist is steering
            _hopper.Assist.Cancel(); // any movement key takes the robot back
        }
        float fwd = (Pressed(Key.W, Key.Up) ? 1 : 0) - (Pressed(Key.S, Key.Down) ? 1 : 0);
        float right = (Pressed(Key.D, Key.Right) ? 1 : 0) - (Pressed(Key.A, Key.Left) ? 1 : 0);
        // Directions relative to where the camera looks, flattened onto the floor.
        Vector3 camForward = (-_camera.GlobalBasis.Z) with { Y = 0 };
        Vector3 camRight = _camera.GlobalBasis.X with { Y = 0 };
        Vector3 dir = camForward.Normalized() * fwd + camRight.Normalized() * right;
        if (dir.LengthSquared() > 1) dir = dir.Normalized();
        float scale = Input.IsKeyPressed(Key.Shift) ? 0.35f : 0.8f;
        input.StickWorld = SimConvert.ToSimXY(dir * scale);
        input.Jump = Input.IsKeyPressed(Key.Space);
        input.YawRate = ((Input.IsKeyPressed(Key.Q) ? 1 : 0) - (Input.IsKeyPressed(Key.E) ? 1 : 0)) * 1.5;
    }

    private static bool Pressed(Key a, Key b) => Input.IsKeyPressed(a) || Input.IsKeyPressed(b);

    /// <summary>The walker is driven in its own frame (W forward, A / D sideways, Q / E turn), like a vehicle.</summary>
    private void ReadWalkerKeys(WalkerRobot w)
    {
        WalkerInput input = w.Input;
        QuadrupedParams p = w.Body.Params;
        input.Gait = _walkerGait;
        input.SitUp = _sitUp;
        if (_world.Time < _spinUntil)
        {
            input.Velocity = new Vec2(0, 0);
            input.TurnRate = SpinRate;
            input.RearUp = false;
            return;
        }
        if (_spinUntil > 0) { input.TurnRate = 0; _spinUntil = 0; }
        if (!Controlled)
        {
            input.Velocity = new Vec2(0, 0);
            input.TurnRate = 0;
            input.RearUp = false;
            return;
        }
        double fwd = (Pressed(Key.W, Key.Up) ? 1 : 0) - (Pressed(Key.S, Key.Down) ? 1 : 0);
        double left = (Pressed(Key.A, Key.Left) ? 1 : 0) - (Pressed(Key.D, Key.Right) ? 1 : 0);
        bool slow = Input.IsKeyPressed(Key.Shift) || _walkerGait == WalkerGait.Crawl;
        double v = slow ? p.MaxSpeed : p.TrotMaxSpeed;
        double k = fwd != 0 && left != 0 ? 1 / System.Math.Sqrt(2) : 1;
        input.Velocity = new Vec2(fwd * v * k, left * v * k);
        input.TurnRate = ((Input.IsKeyPressed(Key.Q) ? 1 : 0) - (Input.IsKeyPressed(Key.E) ? 1 : 0)) * (slow ? p.MaxTurn : p.TrotMaxTurn);
        input.RearUp = Input.IsKeyPressed(Key.Space);
    }

    private void BuildVisuals()
    {
        if (_walker is { } w) BuildWalker(w);
        else BuildHopper(_hopper!);
        BuildOverlays();
    }

    private void BuildWalker(WalkerRobot w)
    {
        _body = new Node3D { Name = "Body" };
        AddChild(_body);
        _body.AddChild(new MeshInstance3D
        {
            Name = "Shell",
            Mesh = new BoxMesh { Size = SimConvert.ToGodot(w.Body.Params.BodySize).Abs() },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.55f, 0.57f, 0.6f), Roughness = 0.6f },
        });
        _body.AddChild(new MeshInstance3D
        {
            Name = "Nose",
            Mesh = new BoxMesh { Size = new Vector3(0.012f, 0.03f, 0.06f) },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = Colors.Red, EmissionEnabled = true, Emission = Colors.Red },
            Position = SimConvert.ToGodot(w.Params.Tof.Position),
        });
        if (w.Gun is { } gun)
            _body.AddChild(new MeshInstance3D
            {
                Name = "Shotgun",
                Mesh = new BoxMesh { Size = SimConvert.ToGodot(new Vec3(0.14, 0.022, 0.022)).Abs() },
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.25f, 0.24f, 0.22f), Metallic = 0.7f, Roughness = 0.4f },
                Position = SimConvert.ToGodot(gun.Params.Muzzle - new Vec3(0.07, 0, 0)),
            });
        if (w.Lidar is not null)
            _body.AddChild(new MeshInstance3D
            {
                Name = "Lidar",
                Mesh = new CylinderMesh { TopRadius = 0.03f, BottomRadius = 0.035f, Height = 0.05f, RadialSegments = 16 },
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.12f, 0.12f, 0.14f), Roughness = 0.3f },
                Position = SimConvert.ToGodot(w.Params.Lidar.Position + new Vec3(0, 0, -0.01)),
            });
        _truthNodes.Add(_body);
        var seg = new CylinderMesh { TopRadius = 0.007f, BottomRadius = 0.007f, Height = 1, RadialSegments = 8, Rings = 1 };
        for (int i = 0; i < 4; i++)
        {
            _walkerLegMats[i] = new StandardMaterial3D { Roughness = 0.5f, AlbedoColor = new Color(0.9f, 0.92f, 0.95f) };
            for (int j = 0; j < 2; j++)
            {
                var m = new MeshInstance3D { Mesh = seg, MaterialOverride = _walkerLegMats[i] };
                AddChild(m);
                _walkerSegments[2 * i + j] = m;
                _truthNodes.Add(m);
            }
        }
    }

    private void UpdateWalker(WalkerRobot w)
    {
        Quadruped q = w.Body;
        _body.Transform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(q.Attitude)), SimConvert.ToGodot(q.Position));
        Mat3 r = Mat3.FromQuat(q.Attitude);
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = q.Legs[i];
            _walkerLegMats[i].AlbedoColor = l.Phase == LegPhase.Swing ? new Color(1f, 0.7f, 0.2f)
                : l.Phase == LegPhase.Free ? new Color(0.75f, 0.45f, 1f)
                : l.Slipping || l.OutOfReach ? new Color(1f, 0.25f, 0.2f) : new Color(0.9f, 0.92f, 0.95f);
            Vector3 hip = SimConvert.ToGodot(q.Position + r * l.Hip), knee = SimConvert.ToGodot(q.Knee(i)), foot = SimConvert.ToGodot(l.Foot);
            Stretch(_walkerSegments[2 * i], hip, knee);
            Stretch(_walkerSegments[2 * i + 1], knee, foot);
        }
    }

    /// <summary>Stretches a unit cylinder from <paramref name="a"/> to <paramref name="b"/> (hidden when the truth is).</summary>
    private void Stretch(MeshInstance3D m, Vector3 a, Vector3 b)
    {
        Vector3 d = b - a;
        float len = d.Length();
        m.Visible = _truthShown && len > 1e-5f;
        if (len < 1e-5f) return;
        Vector3 y = d / len, x = Mathf.Abs(y.Y) < 0.9f ? Vector3.Up.Cross(y).Normalized() : Vector3.Right.Cross(y).Normalized(), z = x.Cross(y);
        m.Transform = new Transform3D(new Basis(x, y * len, z), (a + b) / 2);
    }

    private void BuildHopper(Hopper h)
    {
        HopperParams p = h.Params;
        var hull = new StandardMaterial3D { AlbedoColor = new Color(0.85f, 0.8f, 0.7f), Roughness = 0.6f };
        _body = new Node3D { Name = "Body" };
        AddChild(_body);
        // Everything below is in the body frame, converted with the same axis mapping as the world.
        _body.AddChild(new MeshInstance3D
        {
            Name = "Hub",
            Mesh = new CylinderMesh { TopRadius = 0.018f, BottomRadius = 0.018f, Height = 0.025f, RadialSegments = 16 },
            MaterialOverride = hull,
        });
        _body.AddChild(new MeshInstance3D
        {
            Name = "Heading",
            Mesh = new BoxMesh { Size = new Vector3(0.025f, 0.006f, 0.006f) },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = Colors.Red, EmissionEnabled = true, Emission = Colors.Red },
            Position = SimConvert.ToGodot(new Vec3(0.028, 0, 0.0)),
        });
        Prop[] props = h.Props.Props;
        _propMaterials = new StandardMaterial3D[props.Length];
        for (int i = 0; i < props.Length; i++)
        {
            Vector3 at = SimConvert.ToGodot(props[i].Position);
            var arm = new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3(0.004f, 0.004f, at.Length()) },
                MaterialOverride = hull,
            };
            _body.AddChild(arm);
            arm.LookAtFromPosition(at * 0.5f, at, at.Cross(Vector3.Up).LengthSquared() > 1e-8f ? Vector3.Up : Vector3.Right);
            _propMaterials[i] = new StandardMaterial3D { AlbedoColor = new Color(0.3f, 0.3f, 0.35f, 0.6f), Transparency = BaseMaterial3D.TransparencyEnum.Alpha, EmissionEnabled = true };
            _body.AddChild(new MeshInstance3D
            {
                Name = "Prop" + props[i].Name,
                Mesh = new CylinderMesh { TopRadius = 0.017f, BottomRadius = 0.017f, Height = 0.002f, RadialSegments = 20 },
                MaterialOverride = _propMaterials[i],
                // Disc axis = thrust direction (CylinderMesh runs along local Y).
                Transform = new Transform3D(new Basis(new Quaternion(Vector3.Up, SimConvert.ToGodot(props[i].Direction).Normalized())), at),
            });
        }
        _leg = new MeshInstance3D
        {
            Name = "Leg",
            Mesh = new CylinderMesh { TopRadius = 0.003f, BottomRadius = 0.003f, Height = 1f, RadialSegments = 8 },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.6f, 0.6f, 0.65f), Metallic = 0.8f, Roughness = 0.3f },
        };
        AddChild(_leg);
        _foot = new MeshInstance3D { Name = "Foot", Mesh = new SphereMesh { Radius = 0.007f, Height = 0.014f }, MaterialOverride = _footMaterial };
        AddChild(_foot);
        _truthNodes.Add(_body);
        _truthNodes.Add(_leg);
        _truthNodes.Add(_foot);
    }

    /// <summary>What both units share: the dToF cloud, the laser cloud, moving returns, the go-to target.</summary>
    private void BuildOverlays()
    {

        _cloud = new MultiMeshInstance3D
        {
            Name = "TofPoints",
            Multimesh = new MultiMesh
            {
                TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
                UseColors = true,
                Mesh = new BoxMesh { Size = new Vector3(0.012f, 0.012f, 0.012f) },
                InstanceCount = CloudFrames * 64,
                VisibleInstanceCount = 0,
            },
            MaterialOverride = new StandardMaterial3D { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, VertexColorUseAsAlbedo = true },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
        };
        AddChild(_cloud);
        AddChild(_laserView);
        _movers = new MultiMeshInstance3D
        {
            Name = "MovingPoints",
            Multimesh = new MultiMesh { TransformFormat = MultiMesh.TransformFormatEnum.Transform3D, Mesh = new BoxMesh { Size = new Vector3(0.04f, 0.04f, 0.04f) }, InstanceCount = 512, VisibleInstanceCount = 0 },
            MaterialOverride = new StandardMaterial3D { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = MovingColour },
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
        };
        AddChild(_movers);
        _targetMarker = new MeshInstance3D
        {
            Name = "Target",
            Mesh = new TorusMesh { InnerRadius = 0.3f, OuterRadius = 0.35f, Rings = 32 },
            MaterialOverride = _targetMaterial,
            CastShadow = GeometryInstance3D.ShadowCastingSetting.Off,
            Visible = false,
        };
        AddChild(_targetMarker);
    }

    private void UpdateVisuals()
    {
        if (_body == null) return;
        UpdateCloud();
        UpdateTarget();
        UpdateThing();
        UpdateMission();
        UpdateMovers();
        if (_cabinetView is not null) _cabinetView.Visible = _truthShown;
        if (_walker is { } w)
        {
            UpdateWalker(w);
            _hud.Text = WalkerLine(w) + RadioLine();
            return;
        }
        Hopper h = _hopper!;
        Vector3 body = SimConvert.ToGodot(h.Position);
        _body.Transform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(h.Attitude)), body);
        Vector3 foot = SimConvert.ToGodot(h.FootPosition);
        _foot.Position = foot;
        _footMaterial.AlbedoColor = h.Contact ? new Color(0.2f, 1f, 0.3f) : Colors.Gray;
        // Leg: a unit-height cylinder stretched from the body to the foot.
        Vector3 span = body - foot;
        float len = span.Length();
        if (len > 1e-4f)
        {
            var basis = new Basis(new Quaternion(Vector3.Up, span / len)) * Basis.FromScale(new Vector3(1, len, 1));
            _leg.Transform = new Transform3D(basis, (body + foot) * 0.5f);
        }
        System.ReadOnlySpan<double> thrust = h.Props.Thrust;
        for (int i = 0; i < _propMaterials.Length; i++)
        {
            float k = (float)Mathf.Clamp(thrust[i] / h.Params.ThrustMaxRef, 0, 1);
            _propMaterials[i].Emission = new Color(1f, 0.55f, 0.1f) * k * 3f;
        }
        _hud.Text =
            $"t {_world.Time,6:F2} s   {h.Phase,-8} lift-offs {h.Hops,3}   last apex {h.LastApex * 100,5:F1} cm  hop {h.LastHopLength * 100,5:F1} cm   " +
            $"battery {h.Battery.Soc * 100,5:F1} %  {h.Battery.Voltage:F2} V  {h.Power.Total:F2} W" +
            (h.Fallen ? "   FALLEN (T: reset)" : "") + (_paused ? "   PAUSED" : "") + (TimeScale != 1.0 ? $"   SPEED x{TimeScale:0.##}" : "") + "\n" +
            $"dToF {h.Tof?.Last?.ValidCount ?? 0,2}/64 zones   assist {h.Assist.State}" +
            (h.Assist.Target is { } tg ? $" to ({tg.X:F2}, {tg.Y:F2})" : "") +
            (h.Assist.Lean is { } ln ? $"  lean {Mathf.RadToDeg(ln):F1} deg" : "") + $"   learned hop k {h.Assist.HopK:F2} m\n" +
            RadioLine();
    }

    private string WalkerLine(WalkerRobot w)
    {
        Quadruped q = w.Body;
        WalkerEstimator e = w.Estimator;
        return $"t {_world.Time,6:F2} s   {q.Gait,-5} ({_walkerGait.ToString().ToLowerInvariant()}, mix {q.GaitMix:F2})  steps {q.Steps,4}  slips {q.FootSlips}" +
               $"  speed {MathUtil.Hypot(q.Velocity.X, q.Velocity.Y) * 100,3:F0} cm/s   battery {w.Battery.Soc * 100,5:F1} %  {w.Power.Total:F2} W" +
               (w.Fallen ? "   FALLEN (getting up)" : "") + (q.Stalled ? "   NO FOOTHOLD" : "") + (_paused ? "   PAUSED" : "") +
               (TimeScale != 1.0 ? $"   SPEED x{TimeScale:0.##}" : "") + "\n" +
               $"dToF {w.Tof?.Last?.ValidCount ?? 0,2}/64 zones   Kalman: ±{e.PositionSigma * 100:F1} cm ±{Mathf.RadToDeg(e.YawSigma):F1}°  " +
               $"legs {e.LegUpdates}  still {e.StillUpdates}  slam {e.SlamUpdates}   debug: off by {(e.Position - w.Position).Length * 100:F1} cm\n";
    }

    private string RadioLine()
    {
        RadioLink l = _link;
        BaseStation b = _station;
        Matcher m = b.Matcher;
        MapCorrection c = b.Correction;
        return $"radio {l.Rssi,4:F0} dBm  loss {l.PacketErrorRate * 100,3:F0} %  queue {l.Queued,3}  {l.Throughput,3:F0} kbit/s  " +
               $"latency {l.Latency * 1000,3:F0} ms   base: {b.Map.Count} cells, matched {m.Accepted}/{m.Runs}, loops {m.Loops}, " +
               $"correction ({c.Translation.X:F2}, {c.Translation.Y:F2}, {c.Translation.Z:F2}) m {Mathf.RadToDeg(c.Theta):F1} deg, " +
               $"applied {_unit.CorrectionsApplied}x\n" +
               (b.LastFrame is PlacedFrame f ? $"debug: base station's robot pose vs truth {(f.Position - _unit.Position).Length * 100:F0} cm" : "");
    }

    private void UpdateCloud()
    {
        MultiMesh mm = _cloud.Multimesh;
        if (_world.Time - _lastFrameAt > 1.0 && mm.VisibleInstanceCount > 0) { mm.VisibleInstanceCount = 0; return; } // nothing arriving
        if (!_cloudDirty) return;
        _cloudDirty = false;
        int n = 0;
        foreach (var f in _frames)
            foreach (var p in f)
            {
                if (n >= mm.InstanceCount) break;
                mm.SetInstanceTransform(n, new Transform3D(Basis.Identity, SimConvert.ToGodot(p.Point)));
                // near: yellow, far (4 m): blue
                float k = Mathf.Clamp((float)p.Range / 4f, 0, 1);
                mm.SetInstanceColor(n, new Color(1f - k * 0.8f, 0.9f - k * 0.5f, 0.2f + k * 0.8f));
                n++;
            }
        mm.VisibleInstanceCount = n;
    }

    private void UpdateTarget()
    {
        if (_hopper is null) { _targetMarker.Visible = false; return; }
        GoToAssist a = _hopper.Assist;
        _targetMarker.Visible = a.Target is not null && a.State != GoToState.Idle;
        if (a.Target is not { } t) return;
        double floor = !_truthShown && _station.Map.FloorZ is double fz ? fz : _world.Terrain.Height(t.X, t.Y);
        _targetMarker.Position = SimConvert.ToGodot(t, floor + 0.01);
        _targetMaterial.AlbedoColor = a.State switch
        {
            // workspace colours of the terminal (docs/UI.md): selection, edit, error
            GoToState.Going => new Color("#3fc6ff"),
            GoToState.Arrived => new Color("#ffd400"),
            _ => new Color("#ff5823"),
        };
    }
}
