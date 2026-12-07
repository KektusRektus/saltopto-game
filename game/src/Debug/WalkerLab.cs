using System;
using System.Collections.Generic;
using Godot;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using SimMaterials = Saltopto.Sim.Levels.Materials;

namespace Saltopto.Game.Debug;

/// <summary>
/// Developer lab for the quadruped walker (scenes/WalkerLab.tscn, run it with F6). Ahead of the spawn: loose stones and
/// crates, then a rebar pit; beyond it all the bunker's rubble (heaps, a fallen ceiling slab, barrels, a crate); to
/// the left a 5 cm ledge, to the right three 3 cm steps.
/// I/K: forward/back, J/L: sideways, U/O: turn. T: crawl / trot. H: sit up (nose up) / stand. F: the foothold planner
/// knows about the pit (no-step zone) or not. R: reset (the loose objects too). Mouse drag / wheel: orbit camera.
/// Dev args: -- --walk (walks forward by itself) --trot --shot=x.png [--shot-at=8] (saves a screenshot and quits).
/// </summary>
public partial class WalkerLab : Node3D
{
    private static readonly Vec2 Spawn = new(-1.8, 0);
    private const double PitX0 = 0.2, PitX1 = 1.2, PitHalfY = 0.6, PitDepth = 0.6;

    private Terrain _terrain = null!;
    private PropWorld _world = null!;
    private Quadruped _q = null!;
    private int _toppleN;
    private bool _knowsPit = true, _sit;
    private WalkerGait _gait = WalkerGait.Auto;
    private MeshInstance3D _body = null!, _zone = null!;
    private readonly MeshInstance3D[] _segments = new MeshInstance3D[8];
    private readonly StandardMaterial3D[] _legMats = new StandardMaterial3D[4];
    private readonly List<MeshInstance3D> _propNodes = new();
    private ImmediateMesh _forces = null!;
    private Label _hud = null!;
    private readonly Dictionary<int, StandardMaterial3D> _materials = new();
    private string? _shotPath;
    private double _shotAt = 8, _clock;
    private bool _autoWalk;

    public override void _Ready()
    {
        foreach (string a in OS.GetCmdlineUserArgs())
        {
            if (a == "--walk") _autoWalk = true;
            else if (a == "--trot") _gait = WalkerGait.Trot;
            else if (a == "--crawl") _gait = WalkerGait.Crawl;
            else if (a.StartsWith("--shot=")) _shotPath = a["--shot=".Length..];
            else if (a.StartsWith("--shot-at=")) _shotAt = double.Parse(a["--shot-at=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }
        _terrain = BuildTerrain();
        AddChild(HeightfieldMesh(_terrain));
        foreach (Prim p in _terrain.Prims)
            if (BuildPrim(p) is { } mi) AddChild(mi);
        BuildWorld();

        _body = new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = SimConvert.ToGodot(new QuadrupedParams().BodySize).Abs() },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.55f, 0.57f, 0.6f), Roughness = 0.6f },
        };
        AddChild(_body);
        var seg = new CylinderMesh { TopRadius = 0.007f, BottomRadius = 0.007f, Height = 1, RadialSegments = 8, Rings = 1 };
        for (int i = 0; i < 4; i++)
        {
            _legMats[i] = new StandardMaterial3D { Roughness = 0.5f };
            for (int j = 0; j < 2; j++) AddChild(_segments[2 * i + j] = new MeshInstance3D { Mesh = seg, MaterialOverride = _legMats[i] });
        }
        _forces = new ImmediateMesh();
        AddChild(new MeshInstance3D
        {
            Mesh = _forces,
            MaterialOverride = new StandardMaterial3D { VertexColorUseAsAlbedo = true, ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded },
        });
        _zone = new MeshInstance3D
        {
            Mesh = new PlaneMesh { Size = new Vector2((float)(PitX1 - PitX0 + 0.1), (float)(2 * PitHalfY + 0.1)) },
            Position = new Vector3((float)((PitX0 + PitX1) / 2), 0.01f, 0),
            MaterialOverride = new StandardMaterial3D
            {
                AlbedoColor = new Color(1f, 0.25f, 0.2f, 0.25f), Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, CullMode = BaseMaterial3D.CullModeEnum.Disabled,
            },
        };
        AddChild(_zone);

        AddChild(new DirectionalLight3D { RotationDegrees = new Vector3(-55, 35, 0), LightEnergy = 1.1f, ShadowEnabled = true });
        AddChild(new WorldEnvironment
        {
            Environment = new Godot.Environment
            {
                BackgroundMode = Godot.Environment.BGMode.Color, BackgroundColor = new Color(0.08f, 0.09f, 0.1f),
                AmbientLightSource = Godot.Environment.AmbientSource.Color, AmbientLightColor = new Color(0.45f, 0.47f, 0.5f),
            },
        });
        var cam = new OrbitCamera { Distance = 1.6f, PitchDeg = -30f, YawDeg = 20f, Follow = _body };
        AddChild(cam);
        cam.MakeCurrent();

        var layer = new CanvasLayer();
        AddChild(layer);
        _hud = new Label { Position = new Vector2(12, 10) };
        _hud.AddThemeColorOverride("font_color", new Color(1f, 0.75f, 0.3f));
        layer.AddChild(_hud);
    }

    /// <summary>The loose objects and the walker on them (again on a reset).</summary>
    private void BuildWorld()
    {
        foreach (MeshInstance3D n in _propNodes) n.QueueFree();
        _propNodes.Clear();
        _world = new PropWorld(_terrain);
        // crates: light ones to shove, a heavy flat one to climb onto
        _world.AddCrate(new Vec2(-0.9, 0.45), new Vec3(0.25, 0.3, 0.3), 0.4, 0.2);
        _world.AddCrate(new Vec2(-0.6, -0.55), new Vec3(0.3, 0.3, 0.25), 0.6, -0.3, SimMaterials.BlueHdpe);
        _world.AddCrate(new Vec2(-2.6, -0.4), new Vec3(0.5, 0.6, 0.07), 6, 0.1);
        // loose stones on the way to the pit
        var rng = new Rng(11);
        for (int k = 0; k < 18; k++)
        {
            double r = 0.02 + rng.NextDouble() * 0.035;
            _world.AddStone(new Vec2(-1.3 + rng.NextDouble() * 1.3, (rng.NextDouble() - 0.5) * 0.7), r, 2600 * 4.19 * r * r * r);
        }
        foreach (LooseObject p in _world.Props)
        {
            Mesh mesh = p.Shape == PropShape.Crate
                ? new BoxMesh { Size = SimConvert.ToGodot(p.HalfExtents * 2).Abs() }
                : new SphereMesh { Radius = (float)p.Radius, Height = (float)p.Radius * 2, RadialSegments = 7, Rings = 4 };
            var mi = new MeshInstance3D { Mesh = mesh, MaterialOverride = MaterialFor(p.Material) };
            AddChild(mi);
            _propNodes.Add(mi);
        }
        _q = new Quadruped(new QuadrupedParams(), _world, Footholds(), Spawn);
    }

    private IFootholds Footholds() =>
        new TerrainFootholds(_world, _knowsPit ? p => p.X > PitX0 - 0.05 && p.X < PitX1 + 0.05 && Math.Abs(p.Y) < PitHalfY + 0.05 : null);

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true, Echo: false } k) return;
        switch (k.Keycode)
        {
            case Key.R: BuildWorld(); break;
            case Key.T: _gait = (WalkerGait)(((int)_gait + 1) % 3); break; // crawl, trot, auto
            case Key.H: _sit = !_sit; break;
            case Key.P:
                // tip it over where it stands, onto a side or its back in turn
                _toppleN++;
                double roll = (_toppleN % 3) switch { 1 => 90, 2 => -95, _ => 175 } * Math.PI / 180;
                _q.Topple(new Vec2(_q.Position.X, _q.Position.Y),
                    Quat.FromAxisAngle(Vec3.UnitZ, _q.Attitude.Yaw) * Quat.FromAxisAngle(Vec3.UnitX, roll));
                break;
            case Key.F:
                _knowsPit = !_knowsPit;
                _q.Footholds = Footholds();
                break;
        }
    }

    public override void _Process(double delta)
    {
        static double Axis(Key plus, Key minus) => (Input.IsKeyPressed(plus) ? 1 : 0) - (Input.IsKeyPressed(minus) ? 1 : 0);
        // (crawling by hand it is asked for the crawl's speed; trotting or on auto, for the trot's)
        bool fast = _gait != WalkerGait.Crawl;
        double vMax = fast ? _q.Params.TrotMaxSpeed : _q.Params.MaxSpeed;
        _q.Input.Velocity = new Vec2(Axis(Key.I, Key.K) * vMax, Axis(Key.J, Key.L) * vMax);
        _q.Input.TurnRate = Axis(Key.U, Key.O) * (fast ? _q.Params.TrotMaxTurn : _q.Params.MaxTurn);
        if (_autoWalk) _q.Input.Velocity = new Vec2(vMax, 0);
        _q.Input.Gait = _gait;
        _q.Input.SitUp = _sit;
        _q.Input.RearUp = Input.IsKeyPressed(Key.B);
        int ticks = (int)Math.Round(Math.Min(delta, 0.05) / Quadruped.Dt);
        for (int i = 0; i < ticks; i++)
        {
            _q.Step();
            _world.Step(Quadruped.Dt);
        }

        _body.GlobalTransform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(_q.Attitude)), SimConvert.ToGodot(_q.Position));
        for (int i = 0; i < _propNodes.Count; i++)
        {
            LooseObject p = _world.Props[i];
            _propNodes[i].GlobalTransform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(p.Attitude)), SimConvert.ToGodot(p.Position));
        }
        _zone.Visible = _knowsPit;
        DrawLegs();
        string walking = _q.Gait == WalkerGait.Trot ? "trot" : "crawl";
        string gaitText = _gait == WalkerGait.Auto ? $"AUTO ({walking})" : walking.ToUpperInvariant();
        string mpc = _q.Gait == WalkerGait.Trot ? $"{_q.Mpc.LastStatus}, {_q.Mpc.Solves} plans" : "off (crawl: hip springs)";
        _hud.Text = $"WALKER LAB · I/K fwd  J/L side  U/O turn  T gait: {gaitText}  H sit: {(_sit ? "yes" : "no")}  " +
                    $"F pit known: {(_knowsPit ? "yes" : "no")}  R reset\n" +
                    $"t {_q.Time:F1} s  steps {_q.Steps}  slips {_q.FootSlips}  speed {Math.Sqrt(_q.Velocity.X * _q.Velocity.X + _q.Velocity.Y * _q.Velocity.Y) * 100:F0} cm/s  " +
                    $"nose {_q.Nose.Z * 100:F0} cm  get-ups {_q.Recoveries}\n" +
                    $"mix {_q.GaitMix:F2}  [speed {_q.MixDemand:F2} · ground {_q.MixGround:F2} · steady {_q.MixSteady:F2}]  " +
                    $"MPC {mpc}" +
                    (_q.Rearing ? "  REARING" : "") + (_q.Fallen ? "  FALLEN" : "") + (_q.Trapped ? "  TRAPPED" : "") + (_q.Stalled ? "  STALLED (no foothold)" : "");

        _clock += delta;
        if (_shotPath != null && _clock >= _shotAt)
        {
            GetViewport().GetTexture().GetImage().SavePng(_shotPath);
            _shotPath = null;
            GetTree().Quit();
        }
    }

    private void DrawLegs()
    {
        _forces.ClearSurfaces();
        _forces.SurfaceBegin(Mesh.PrimitiveType.Lines);
        Mat3 r = Mat3.FromQuat(_q.Attitude);
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = _q.Legs[i];
            _legMats[i].AlbedoColor = l.Phase == LegPhase.Free ? new Color(0.75f, 0.45f, 1f)
                : l.Phase == LegPhase.Swing ? new Color(1f, 0.7f, 0.2f)
                : l.Slipping || l.OutOfReach ? new Color(1f, 0.25f, 0.2f)
                : l.OnProp ? new Color(0.4f, 1f, 0.5f) : new Color(0.9f, 0.92f, 0.95f);
            Vector3 hip = SimConvert.ToGodot(_q.Position + r * l.Hip), knee = SimConvert.ToGodot(_q.Knee(i)), foot = SimConvert.ToGodot(l.Foot);
            Place(_segments[2 * i], hip, knee);
            Place(_segments[2 * i + 1], knee, foot);
            // the ground's push on a standing foot, 1 cm per newton
            if (l.Phase == LegPhase.Stance)
            {
                var c = new Color(0.3f, 0.8f, 1f);
                _forces.SurfaceSetColor(c);
                _forces.SurfaceAddVertex(foot);
                _forces.SurfaceSetColor(c);
                _forces.SurfaceAddVertex(foot + SimConvert.ToGodot(l.Force) * 0.01f);
            }
        }
        _forces.SurfaceAddVertex(Vector3.Zero); // an empty surface is an error: keep one degenerate line
        _forces.SurfaceAddVertex(Vector3.Zero);
        _forces.SurfaceEnd();
    }

    /// <summary>Stretches a unit cylinder from <paramref name="a"/> to <paramref name="b"/>.</summary>
    private static void Place(MeshInstance3D m, Vector3 a, Vector3 b)
    {
        Vector3 d = b - a;
        float len = d.Length();
        if (len < 1e-5f) { m.Visible = false; return; }
        m.Visible = true;
        Vector3 y = d / len, x = Mathf.Abs(y.Y) < 0.9f ? Vector3.Up.Cross(y).Normalized() : Vector3.Right.Cross(y).Normalized(), z = x.Cross(y);
        m.GlobalTransform = new Transform3D(new Basis(x, y * len, z), (a + b) / 2);
    }

    // ---------------------------------------------------------------- the test ground

    /// <summary>Floor, the rebar pit, ledge and steps, and the bunker's rubble beyond the pit.</summary>
    private static Terrain BuildTerrain()
    {
        var t = new Terrain(9, 0.025);
        for (int iy = 0; iy < t.N; iy++)
            for (int ix = 0; ix < t.N; ix++)
            {
                double x = t.Origin + ix * t.Resolution, y = t.Origin + iy * t.Resolution;
                int k = t.Index(ix, iy);
                float h = 0;
                t.Materials[k] = SimMaterials.ConcreteFloor;
                if (x > PitX0 && x < PitX1 && Math.Abs(y) < PitHalfY) { h = -(float)PitDepth; t.Materials[k] = SimMaterials.DarkRock; }
                else if (y > 1.0 && x > -3) h = 0.05f;
                else if (y < -1.0 && x > -3) h = 0.03f * (float)Math.Clamp(Math.Floor((x + 3) / 0.6) + 1, 1, 3);
                t.Heights[k] = h;
            }
        var rng = new Rng(5);
        // rebar in the pit, as the bunker generator puts it: bars standing up from the bottom and some lying across
        double cx = (PitX0 + PitX1) / 2, hx = (PitX1 - PitX0) / 2;
        for (int b = 0; b < 10; b++)
        {
            double bx = cx + (rng.NextDouble() - 0.5) * 2 * (hx - 0.05), by = (rng.NextDouble() - 0.5) * 2 * (PitHalfY - 0.05);
            var axis = new Vec3((rng.NextDouble() - 0.5) * 0.7, (rng.NextDouble() - 0.5) * 0.7, 1).Normalized();
            double len = PitDepth + 0.05 + rng.NextDouble() * 0.15;
            t.AddCylinder(new Vec3(bx, by, -PitDepth) + axis * (len / 2), axis, 0.006, len, SimMaterials.RustySteel, "rebar");
        }
        for (int b = 0; b < 3; b++)
        {
            bool alongX = b != 1;
            double z = -0.1 - rng.NextDouble() * 0.25, off = (rng.NextDouble() - 0.5) * 2 * ((alongX ? PitHalfY : hx) - 0.1);
            Vec3 at = alongX ? new Vec3(cx, off, z) : new Vec3(cx + off, 0, z);
            t.AddCylinder(at, alongX ? Vec3.UnitX : Vec3.UnitY, 0.006, 2 * (alongX ? hx : PitHalfY) + 0.2, SimMaterials.RustySteel, "rebar");
        }
        // beyond the pit: rubble heaps of three sizes, a fallen ceiling slab on its own rubble, barrels, a crate
        BunkerGenerator.StampRubble(t, 1.9, 0.5, 0.3, 0.08, rng);
        BunkerGenerator.StampRubble(t, 2.0, -0.4, 0.45, 0.14, rng);
        BunkerGenerator.StampRubble(t, 2.9, 0.1, 0.6, 0.2, rng);
        t.AddBox(new Vec3(3.4, -0.9, 0.25), new Vec3(1.2, 0.9, 0.12), SimMaterials.Concrete, "slab", 0.4, 0.35, 0.1);
        BunkerGenerator.StampRubble(t, 3.8, -1.2, 0.45, 0.18, rng);
        t.AddCylinder(new Vec3(2.4, 1.3, 0.44), Vec3.UnitZ, 0.29, 0.88, SimMaterials.RustySteel, "barrel");
        t.AddCylinder(new Vec3(3.0, 1.4, 0.29), new Vec3(1, 0.2, 0), 0.29, 0.88, SimMaterials.PaintedSteel, "barrel");
        t.AddBox(new Vec3(1.7, -1.4, 0.22), new Vec3(0.44, 0.44, 0.44), SimMaterials.Wood, "crate", 0.5);
        // behind the start: a low platform to climb (12 cm) and a wall to rear up against
        t.AddBox(new Vec3(-3.4, 0.45, 0.06), new Vec3(0.7, 0.7, 0.12), SimMaterials.Concrete, "platform");
        t.AddBox(new Vec3(-4.0, -0.45, 0.4), new Vec3(0.1, 0.9, 0.8), SimMaterials.Concrete, "wall");
        t.BuildGrid();
        return t;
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
                mesh = new BoxMesh { Size = new Vector3((float)p.HalfExtents.X * 2, (float)p.HalfExtents.Z * 2, (float)p.HalfExtents.Y * 2) };
                basis = SimConvert.ToGodot(p.Rotation);
                break;
            case PrimType.Cylinder:
                mesh = new CylinderMesh { TopRadius = (float)p.Radius, BottomRadius = (float)p.Radius, Height = (float)p.HalfLength * 2, RadialSegments = 16, Rings = 1 };
                basis = new Basis(new Quaternion(Vector3.Up, SimConvert.ToGodot(p.Axis).Normalized()));
                break;
            default:
                return null;
        }
        return new MeshInstance3D { Mesh = mesh, MaterialOverride = MaterialFor(p.Material), Transform = new Transform3D(basis, SimConvert.ToGodot(p.Center)) };
    }

    private static MeshInstance3D HeightfieldMesh(Terrain t)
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
                // material colour with a 25 cm checker on the floor, so steps and speed are easy to judge
                Color c = SimConvert.ToColor(SimMaterials.All[t.Materials[k]].Color);
                bool odd = ((int)Math.Floor(x / 0.25) + (int)Math.Floor(y / 0.25)) % 2 != 0;
                colors[k] = t.Heights[k] < -0.1f ? c.Darkened(0.5f) : odd ? c : c.Darkened(0.15f);
            }
        var indices = new int[(n - 1) * (n - 1) * 6];
        int w = 0;
        for (int iy = 0; iy < n - 1; iy++)
            for (int ix = 0; ix < n - 1; ix++)
            {
                int k = iy * n + ix;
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
            Mesh = mesh,
            MaterialOverride = new StandardMaterial3D { VertexColorUseAsAlbedo = true, Roughness = 0.95f, CullMode = BaseMaterial3D.CullModeEnum.Disabled },
        };
    }
}
