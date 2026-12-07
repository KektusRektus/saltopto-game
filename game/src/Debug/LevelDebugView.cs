using System.Collections.Generic;
using Godot;
using Saltopto.Sim.Levels;
using SimMaterials = Saltopto.Sim.Levels.Materials;

namespace Saltopto.Game.Debug;

/// <summary>
/// Debug "truth" view of a generated bunker: heightfield coloured by material, primitives as plain shapes,
/// spawn (green) and way in (red). Not what the player sees; the player only gets sensor data.
/// A hopper (<see cref="HopperDebugView"/>) is placed at the spawn.
/// Keys: R / Shift+R next / previous seed, C toggle ceiling, G hide the true level (see only the base station's map),
/// F follow the robot / free camera, H toggle this help.
/// </summary>
public partial class LevelDebugView : Node3D
{
    [Export] public int Seed = 7;
    /// <summary>The run's settings from the Play menu (size, debris, difficulty); the seed above wins.</summary>
    public Saltopto.Sim.Play.PlaySetup Setup { get; set; } = Saltopto.Sim.Play.PlaySetup.Default(7);
    /// <summary>Start with the true level hidden (only the base station's map) and without the help text.</summary>
    [Export] public bool OperatorView;

    /// <summary>The hopper of the current level (replaced on a new seed).</summary>
    public HopperDebugView? Hopper => _hopper;
    /// <summary>Raised after a new level was built.</summary>
    public event System.Action? Rebuilt;
    public bool TruthShown => _showTruth;

    private Node3D? _levelRoot;
    private readonly List<Node3D> _ceiling = new();
    private bool _showCeiling;
    /// <summary>The true geometry (heightfield and prims other than the ceiling).</summary>
    private readonly List<Node3D> _truth = new();
    private bool _showTruth = true;
    private Label? _help;
    private OrbitCamera _camera = null!;
    private HopperDebugView? _hopper;
    private bool _follow = true;
    /// <summary>Spawn / way-in markers: sized for the whole level, so hidden while the camera is at robot scale.</summary>
    private readonly List<Node3D> _markers = new();
    private readonly Dictionary<int, StandardMaterial3D> _materials = new();

    public override void _Ready()
    {
        AddEnvironment();
        _camera = new OrbitCamera { Name = "OrbitCamera", Current = true };
        AddChild(_camera);
        var ui = new CanvasLayer();
        _help = new Label { Position = new Vector2(12, 10) };
        _help.AddThemeColorOverride("font_color", Colors.White);
        _help.AddThemeColorOverride("font_outline_color", Colors.Black);
        _help.AddThemeConstantOverride("outline_size", 4);
        _showTruth = !OperatorView && System.Array.IndexOf(OS.GetCmdlineUserArgs(), "--demo-map") < 0;
        _help.Visible = !OperatorView;
        ui.AddChild(_help);
        AddChild(ui);
        Rebuild();
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true, Echo: false } key) return;
        switch (key.Keycode)
        {
            case Key.R or Key.C or Key.G when OperatorView:
                break; // the terminal has its own keys (debug panel: seed, truth)
            case Key.R:
                NextSeed(key.ShiftPressed ? -1 : 1);
                break;
            case Key.C:
                _showCeiling = !_showCeiling;
                ApplyTruthVisibility();
                UpdateHelp();
                break;
            case Key.G:
                _showTruth = !_showTruth;
                ApplyTruthVisibility();
                ApplyCameraMode();
                UpdateHelp();
                break;
            case Key.F:
                _follow = !_follow;
                ApplyCameraMode();
                UpdateHelp();
                break;
            case Key.H:
                if (_help != null) _help.Visible = !_help.Visible;
                break;
        }
    }

    /// <summary>Generates another bunker (R / Shift+R).</summary>
    public void NextSeed(int step)
    {
        Seed += step;
        Rebuild();
    }

    private void Rebuild()
    {
        _levelRoot?.QueueFree();
        _ceiling.Clear();
        _truth.Clear();
        _markers.Clear();
        _levelRoot = new Node3D { Name = "Level" };
        AddChild(_levelRoot);

        ulong t0 = Time.GetTicksUsec();
        BunkerLevel level = BunkerGenerator.Generate(Seed, Setup.Bunker);
        ulong t1 = Time.GetTicksUsec();

        MeshInstance3D field = BuildHeightfield(level.Terrain);
        _levelRoot.AddChild(field);
        _truth.Add(field);
        foreach (Prim p in level.Terrain.Prims)
        {
            MeshInstance3D? mi = BuildPrim(p);
            if (mi == null) continue;
            _levelRoot.AddChild(mi);
            if (p.Kind == "ceiling") _ceiling.Add(mi);
            else _truth.Add(mi);
        }
        AddMarker(level.Terrain, level.Spawn, new Color(0.2f, 1f, 0.3f), "spawn");
        AddMarker(level.Terrain, level.Base, new Color(1f, 0.25f, 0.2f), "way in");
        _hopper = new HopperDebugView(level, _camera, Setup.Difficulty, Setup.Unit.Walker) { HudVisible = !OperatorView };
        _levelRoot.AddChild(_hopper);
        ApplyTruthVisibility();
        ApplyCameraMode();

        GD.Print($"Bunker seed {Seed}: {level.Terrain.Prims.Count} prims, {level.Rooms.Count} rooms, " +
                 $"{level.Puddles.Count} puddles, generated in {(t1 - t0) / 1000.0:F1} ms");
        UpdateHelp();
        Rebuilt?.Invoke();
    }

    /// <summary>Shows or hides the true level and robot (the operator sees only the base station's map).</summary>
    public void SetTruth(bool shown)
    {
        _showTruth = shown;
        ApplyTruthVisibility();
        ApplyCameraMode();
        UpdateHelp();
    }

    /// <summary>Background of the 3D view.</summary>
    public Color Background
    {
        set { if (_environment != null) _environment.BackgroundColor = value; }
    }
    private Godot.Environment? _environment;

    private void ApplyTruthVisibility()
    {
        foreach (Node3D n in _truth) n.Visible = _showTruth;
        foreach (Node3D n in _ceiling) n.Visible = _showTruth && _showCeiling;
        if (_hopper != null) _hopper.TruthShown = _showTruth;
    }

    private void ApplyCameraMode()
    {
        _camera.Follow = !_follow ? null : _showTruth ? _hopper?.Body : _hopper?.MapRobot ?? _hopper?.Body;
        foreach (Node3D m in _markers) m.Visible = !_follow;
        if (_hopper != null) _hopper.Controlled = _follow;
        if (_follow)
        {
            bool demoMap = OperatorView || System.Array.IndexOf(OS.GetCmdlineUserArgs(), "--demo-map") >= 0;
            _camera.Distance = demoMap ? 3.5f : 0.7f;
            _camera.PitchDeg = demoMap ? -55f : -25f;
        }
        else
        {
            _camera.Distance = 18f;
            _camera.PitchDeg = -60f;
        }
    }

    private void UpdateHelp()
    {
        if (_help == null) return;
        _help.Text = $"Bunker seed {Seed}   (truth debug view)\n" +
                     "R / Shift+R: next / previous seed    C: ceiling " + (_showCeiling ? "on" : "off") +
                     "    G: true level and robot " + (_showTruth ? "shown" : "hidden (operator view)") +
                     "    F: camera " + (_follow ? "follows robot" : "free") + "    H: hide help\n" +
                     "Left drag: orbit    Wheel: zoom" + (_follow ? "" : "    WASD: move    Q/E: down/up") + "\n" +
                     (_follow
                         ? (Setup.Unit.Walker
                               ? "Walker: W/S forward/back   A/D sideways   Q/E: turn   Shift: slow   G: gait (auto/crawl/trot)   H: sit up   Space held: rear up   T: reset\n" +
                                 "P: pause   M: slow motion   V: dToF points (placed with the robot's own Kalman estimate)\n"
                               : "Robot: WASD/arrows hop (relative to camera)   Space: hop in place   Q/E: turn   Shift: gentle   T: reset   P: pause   M: slow motion\n" +
                                 "Right click on the floor: hop there (any movement key takes over)   V: dToF points (placed with the robot's own estimate)\n") +
                           "B: base station map (points / surface / both / off): built only from radio packets, drift corrected by scan matching"
                         : "Robot keys work only while the camera follows it (F)");
    }

    private StandardMaterial3D MaterialFor(int index)
    {
        if (!_materials.TryGetValue(index, out var mat))
        {
            mat = new StandardMaterial3D { AlbedoColor = SimConvert.ToColor(SimMaterials.All[index].Color), Roughness = 0.9f };
            _materials[index] = mat;
        }
        return mat;
    }

    private MeshInstance3D? BuildPrim(Prim p)
    {
        Mesh mesh;
        Basis basis;
        switch (p.Type)
        {
            case PrimType.Box:
                mesh = new BoxMesh
                {
                    // Godot box axes: X = sim x, Y = sim z, Z = sim y (the sign does not matter for a size).
                    Size = new Vector3((float)p.HalfExtents.X * 2, (float)p.HalfExtents.Z * 2, (float)p.HalfExtents.Y * 2),
                };
                basis = SimConvert.ToGodot(p.Rotation);
                break;
            case PrimType.Cylinder:
            case PrimType.Ring: // drawn solid in the debug view
                mesh = new CylinderMesh
                {
                    TopRadius = (float)p.Radius, BottomRadius = (float)p.Radius, Height = (float)p.HalfLength * 2,
                    RadialSegments = 20, Rings = 1,
                };
                // CylinderMesh runs along local Y: rotate Y onto the prim's axis.
                basis = new Basis(new Quaternion(Vector3.Up, SimConvert.ToGodot(p.Axis).Normalized()));
                break;
            case PrimType.Leaf:
                mesh = new SphereMesh { Radius = (float)p.Radius, Height = (float)p.Radius * 2 };
                basis = Basis.Identity;
                break;
            default:
                return null;
        }
        return new MeshInstance3D
        {
            Name = p.Kind,
            Mesh = mesh,
            MaterialOverride = MaterialFor(p.Material),
            Transform = new Transform3D(basis, SimConvert.ToGodot(p.Center)),
        };
    }

    private MeshInstance3D BuildHeightfield(Terrain t)
    {
        int n = t.N;
        var verts = new Vector3[n * n];
        var normals = new Vector3[n * n];
        var colors = new Color[n * n];
        for (int iy = 0; iy < n; iy++)
            for (int ix = 0; ix < n; ix++)
            {
                int k = t.Index(ix, iy);
                double x = t.Origin + ix * t.Resolution, y = t.Origin + iy * t.Resolution;
                verts[k] = new Vector3((float)x, t.Heights[k], (float)-y);
                normals[k] = SimConvert.ToGodot(t.Normal(x, y));
                colors[k] = SimConvert.ToColor(SimMaterials.All[t.Materials[k]].Color);
            }
        var indices = new int[(n - 1) * (n - 1) * 6];
        int w = 0;
        for (int iy = 0; iy < n - 1; iy++)
            for (int ix = 0; ix < n - 1; ix++)
            {
                int k = iy * n + ix;
                // Godot treats clockwise triangles (seen from the front) as front faces.
                indices[w++] = k; indices[w++] = k + 1; indices[w++] = k + n;
                indices[w++] = k + 1; indices[w++] = k + n + 1; indices[w++] = k + n;
            }
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts;
        arrays[(int)Mesh.ArrayType.Normal] = normals;
        arrays[(int)Mesh.ArrayType.Color] = colors;
        arrays[(int)Mesh.ArrayType.Index] = indices;
        var mesh = new ArrayMesh();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return new MeshInstance3D
        {
            Name = "Heightfield",
            Mesh = mesh,
            MaterialOverride = new StandardMaterial3D { VertexColorUseAsAlbedo = true, Roughness = 0.95f, CullMode = BaseMaterial3D.CullModeEnum.Disabled },
        };
    }

    private void AddMarker(Terrain t, Saltopto.Sim.Numerics.Vec2 at, Color color, string text)
    {
        double floor = t.Height(at.X, at.Y);
        var marker = new MeshInstance3D
        {
            Mesh = new SphereMesh { Radius = 0.08f, Height = 0.16f },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = color, EmissionEnabled = true, Emission = color },
            Position = SimConvert.ToGodot(at, floor + 0.08),
        };
        _levelRoot!.AddChild(marker);
        var label = new Label3D
        {
            Text = text, Billboard = BaseMaterial3D.BillboardModeEnum.Enabled, Modulate = color, FontSize = 64, PixelSize = 0.008f, OutlineSize = 12,
            Position = SimConvert.ToGodot(at, floor + 0.35), NoDepthTest = true,
        };
        _levelRoot.AddChild(label);
        _markers.Add(marker);
        _markers.Add(label);
    }

    private void AddEnvironment()
    {
        var env = new Godot.Environment
        {
            BackgroundMode = Godot.Environment.BGMode.Color,
            BackgroundColor = new Color(0.05f, 0.05f, 0.07f),
            AmbientLightSource = Godot.Environment.AmbientSource.Color,
            AmbientLightColor = new Color(0.55f, 0.55f, 0.6f),
            AmbientLightEnergy = 0.6f,
        };
        _environment = env;
        AddChild(new WorldEnvironment { Environment = env });
        AddChild(new DirectionalLight3D
        {
            ShadowEnabled = true,
            RotationDegrees = new Vector3(-60, 35, 0),
            LightEnergy = 1.1f,
        });
    }
}
