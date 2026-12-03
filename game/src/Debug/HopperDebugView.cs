using Godot;
using Saltopto.Sim;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Game.Debug;

/// <summary>
/// Debug "truth" view of one hopper driven by the simulation: body, props (glow = thrust), leg and foot (green on the
/// ground), heading marker, and a telemetry line. Keyboard: WASD / arrows hop relative to the camera, Space hop in
/// place, Q / E turn, Shift gentle, T reset, P pause, M slow motion. Not what the player sees.
/// </summary>
public partial class HopperDebugView : Node3D
{
    private const int RngSeed = 4242;
    private const int MaxStepsPerFrame = 4000;

    private readonly BunkerLevel _level;
    private readonly Camera3D _camera;
    private World _world = null!;
    private Hopper _hopper = null!;
    private double _accumulator;
    private bool _paused;
    private bool _slow;

    private Node3D _body = null!;
    private MeshInstance3D _leg = null!;
    private MeshInstance3D _foot = null!;
    private readonly StandardMaterial3D _footMaterial = new() { AlbedoColor = Colors.Gray };
    private StandardMaterial3D[] _propMaterials = [];
    private Label _hud = null!;

    /// <summary>Whether the keyboard drives the robot (false: the keys belong to the free camera).</summary>
    public bool Controlled { get; set; } = true;

    /// <summary>The node that follows the robot's body (for the camera).</summary>
    public Node3D Body => _body;

    public HopperDebugView(BunkerLevel level, Camera3D camera)
    {
        _level = level;
        _camera = camera;
        Name = "Hopper";
    }

    // Godot needs a parameterless constructor for scripts; this view is only created from code.
    public HopperDebugView() : this(null!, null!) { }

    public override void _Ready()
    {
        ResetRobot();
        BuildVisuals();
        var ui = new CanvasLayer();
        _hud = new Label { AnchorTop = 1, AnchorBottom = 1, OffsetTop = -40, OffsetLeft = 12 };
        _hud.AddThemeColorOverride("font_color", Colors.White);
        _hud.AddThemeColorOverride("font_outline_color", Colors.Black);
        _hud.AddThemeConstantOverride("outline_size", 4);
        ui.AddChild(_hud);
        AddChild(ui);
        UpdateVisuals();
    }

    private void ResetRobot()
    {
        _world = new World(_level.Terrain);
        _hopper = _world.AddHopper(new HopperParams(), new Rng(RngSeed), _level.Spawn);
        _accumulator = 0;
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (!Controlled || e is not InputEventKey { Pressed: true, Echo: false } key) return;
        switch (key.Keycode)
        {
            case Key.T: ResetRobot(); break;
            case Key.P: _paused = !_paused; break;
            case Key.M: _slow = !_slow; break;
            default: return;
        }
        GetViewport().SetInputAsHandled();
    }

    public override void _PhysicsProcess(double delta)
    {
        ReadKeyboard();
        if (!_paused)
        {
            _accumulator += delta * (_slow ? 0.1 : 1.0);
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
        HopperInput input = _hopper.Input;
        // `godot -- --demo-hop`: hop forward without a keyboard (screenshots, smoke runs).
        if (System.Array.IndexOf(OS.GetCmdlineUserArgs(), "--demo-hop") >= 0)
        {
            input.StickWorld = _world.Time > 1 ? new Vec2(0, 0.6) : new Vec2(0, 0);
            return;
        }
        if (!Controlled)
        {
            input.StickWorld = new Vec2(0, 0);
            input.Jump = false;
            input.YawRate = 0;
            return;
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

    private void BuildVisuals()
    {
        HopperParams p = _hopper.Params;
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
        Prop[] props = _hopper.Props.Props;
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
    }

    private void UpdateVisuals()
    {
        if (_body == null) return;
        Hopper h = _hopper;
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
            (h.Fallen ? "   FALLEN (T: reset)" : "") + (_paused ? "   PAUSED" : "") + (_slow ? "   SLOW x0.1" : "");
    }
}
