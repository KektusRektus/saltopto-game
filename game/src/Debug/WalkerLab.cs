using System;
using Godot;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;

namespace Saltopto.Game.Debug;

/// <summary>
/// Developer lab for the quadruped walker (scenes/WalkerLab.tscn, run it with F6): a small test ground with a
/// rebar-less pit, a low ledge and a few steps, the robot drawn as its body box and two-segment legs.
/// I/K: forward/back, J/L: sideways, U/O: turn. F: the foothold planner knows about the pit (no-step zone) or not.
/// R: reset. Mouse drag / wheel: orbit camera (it follows the robot).
/// </summary>
public partial class WalkerLab : Node3D
{
    private static readonly Vec2 Spawn = new(-1.5, 0);
    private const double PitX0 = 0, PitX1 = 1, PitHalfY = 0.6, PitDepth = 0.6;

    private Terrain _terrain = null!;
    private Quadruped _q = null!;
    private bool _knowsPit = true;
    private MeshInstance3D _body = null!, _zone = null!;
    private ImmediateMesh _legs = null!;
    private readonly MeshInstance3D[] _segments = new MeshInstance3D[8];
    private readonly StandardMaterial3D[] _legMats = new StandardMaterial3D[4];
    private Label _hud = null!;
    private string? _shotPath;
    private double _shotAt = 8, _clock;
    private bool _autoWalk;

    public override void _Ready()
    {
        // dev: -- --walk (walks forward by itself) --shot=x.png [--shot-at=8] (saves a screenshot and quits)
        foreach (string a in OS.GetCmdlineUserArgs())
        {
            if (a == "--walk") _autoWalk = true;
            else if (a.StartsWith("--shot=")) _shotPath = a["--shot=".Length..];
            else if (a.StartsWith("--shot-at=")) _shotAt = double.Parse(a["--shot-at=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }
        _terrain = BuildTerrain();
        AddChild(HeightfieldMesh(_terrain));
        _q = new Quadruped(new QuadrupedParams(), _terrain, Footholds(), Spawn);

        _body = new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = SimConvert.ToGodot(_q.Params.BodySize).Abs() },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.55f, 0.57f, 0.6f), Roughness = 0.6f },
        };
        AddChild(_body);
        _legs = new ImmediateMesh();
        AddChild(new MeshInstance3D
        {
            Mesh = _legs,
            MaterialOverride = new StandardMaterial3D { VertexColorUseAsAlbedo = true, ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded },
        });
        var seg = new CylinderMesh { TopRadius = 0.007f, BottomRadius = 0.007f, Height = 1, RadialSegments = 8, Rings = 1 };
        for (int i = 0; i < 4; i++)
        {
            _legMats[i] = new StandardMaterial3D { Roughness = 0.5f };
            for (int j = 0; j < 2; j++) AddChild(_segments[2 * i + j] = new MeshInstance3D { Mesh = seg, MaterialOverride = _legMats[i] });
        }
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

    private IFootholds Footholds() =>
        new TerrainFootholds(_terrain, _knowsPit ? p => p.X > PitX0 - 0.05 && p.X < PitX1 + 0.05 && Math.Abs(p.Y) < PitHalfY + 0.05 : null);

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true, Echo: false } k) return;
        if (k.Keycode == Key.R) _q.Reset(Spawn, 0);
        if (k.Keycode == Key.F)
        {
            _knowsPit = !_knowsPit;
            _q.Footholds = Footholds();
        }
    }

    public override void _Process(double delta)
    {
        static double Axis(Key plus, Key minus) => (Input.IsKeyPressed(plus) ? 1 : 0) - (Input.IsKeyPressed(minus) ? 1 : 0);
        _q.Input.Velocity = new Vec2(Axis(Key.I, Key.K) * _q.Params.MaxSpeed, Axis(Key.J, Key.L) * _q.Params.MaxSpeed);
        _q.Input.TurnRate = Axis(Key.U, Key.O) * _q.Params.MaxTurn;
        if (_autoWalk) _q.Input.Velocity = new Vec2(_q.Params.MaxSpeed, 0);
        _clock += delta;
        if (_shotPath != null && _clock >= _shotAt)
        {
            GetViewport().GetTexture().GetImage().SavePng(_shotPath);
            _shotPath = null;
            GetTree().Quit();
        }
        _q.Run(Math.Min(delta, 0.05));

        _body.GlobalTransform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(_q.Attitude)), SimConvert.ToGodot(_q.Position));
        _zone.Visible = _knowsPit;
        DrawLegs();
        _hud.Text = $"WALKER LAB · I/K fwd  J/L side  U/O turn  F pit known: {(_knowsPit ? "yes" : "no")}  R reset\n" +
                    $"t {_q.Time:F1} s  steps {_q.Steps}  pos {_q.Position.X:F2} {_q.Position.Y:F2} {_q.Position.Z:F2} m" +
                    (_q.Fallen ? "  FALLEN" : "") + (_q.Trapped ? "  TRAPPED" : "") + (_q.Stalled ? "  STALLED (no foothold)" : "");
    }

    private void DrawLegs()
    {
        _legs.ClearSurfaces();
        _legs.SurfaceBegin(Mesh.PrimitiveType.Lines);
        Mat3 r = Mat3.FromQuat(_q.Attitude);
        for (int i = 0; i < 4; i++)
        {
            QuadrupedLeg l = _q.Legs[i];
            Color c = l.Phase == LegPhase.Swing ? new Color(1f, 0.7f, 0.2f)
                : l.Slipping || l.OutOfReach ? new Color(1f, 0.25f, 0.2f) : new Color(0.9f, 0.92f, 0.95f);
            Vector3 hip = SimConvert.ToGodot(_q.Position + r * l.Hip), knee = SimConvert.ToGodot(_q.Knee(i)), foot = SimConvert.ToGodot(l.Foot);
            _legMats[i].AlbedoColor = c;
            Place(_segments[2 * i], hip, knee);
            Place(_segments[2 * i + 1], knee, foot);
            // the ground's push on a standing foot, 1 cm per newton
            if (l.Phase == LegPhase.Stance) Line(foot, foot + SimConvert.ToGodot(l.Force) * 0.01f, new Color(0.3f, 0.8f, 1f));
        }
        _legs.SurfaceEnd();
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

    private void Line(Vector3 a, Vector3 b, Color c)
    {
        _legs.SurfaceSetColor(c);
        _legs.SurfaceAddVertex(a);
        _legs.SurfaceSetColor(c);
        _legs.SurfaceAddVertex(b);
    }

    /// <summary>Flat floor, a pit ahead of the spawn, a 5 cm ledge to the left and three 3 cm steps to the right.</summary>
    private static Terrain BuildTerrain()
    {
        var t = new Terrain(8, 0.025);
        for (int iy = 0; iy < t.N; iy++)
            for (int ix = 0; ix < t.N; ix++)
            {
                double x = t.Origin + ix * t.Resolution, y = t.Origin + iy * t.Resolution;
                float h = 0;
                if (x > PitX0 && x < PitX1 && Math.Abs(y) < PitHalfY) h = -(float)PitDepth;
                else if (y > 1.0 && x > -2.5) h = 0.05f;
                else if (y < -1.0 && x > -2.5) h = 0.03f * (float)Math.Clamp(Math.Floor((x + 2.5) / 0.6) + 1, 1, 3);
                t.Heights[t.Index(ix, iy)] = h;
            }
        t.BuildGrid();
        return t;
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
                // a 25 cm checker so steps and speed are easy to judge
                bool odd = ((int)Math.Floor(x / 0.25) + (int)Math.Floor(y / 0.25)) % 2 != 0;
                float g = t.Heights[k] < -0.1f ? 0.15f : odd ? 0.42f : 0.36f;
                colors[k] = new Color(g, g, g * 1.05f);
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
