using System.Collections.Generic;
using Godot;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;

namespace Saltopto.Game.Debug;

/// <summary>
/// The base station's map as the operator would see it: built only from received packets. Points (cell means,
/// coloured by height) and the surface triangles from the 8x8 zone grids, both from the snapshots the base station
/// prepares (<see cref="BaseStation.DisplayPoints"/>, <see cref="BaseStation.TakeChunkUpdates"/>), and the robot
/// where the base station believes it is (the pose of the last received frame, corrected by scan matching). That
/// pose and the map share one frame; the true robot does not (reference: <c>robotM</c> at <c>sim.lastRx</c>).
/// </summary>
public partial class BaseMapView : Node3D
{
    public enum Mode { Points, Surface, Both, Off }

    private BaseStation _station;
    private int _serial = -1;
    private readonly MeshInstance3D _points;
    private readonly MeshInstance3D _pending;
    private readonly Node3D _surfaceRoot;
    private readonly Node3D _ghost;
    private readonly Dictionary<int, MeshInstance3D> _chunks = new();
    private readonly StandardMaterial3D _pointMaterial = new()
    {
        ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, VertexColorUseAsAlbedo = true, UsePointSize = true, PointSize = 3,
    };
    private readonly StandardMaterial3D _surfaceMaterial = new()
    {
        VertexColorUseAsAlbedo = true, Roughness = 0.9f, CullMode = BaseMaterial3D.CullModeEnum.Disabled,
    };

    public Mode Shown { get; private set; } = Mode.Points;
    /// <summary>Most map points drawn (0 = all), far ones thinned first (see <see cref="CloudThinning"/>).</summary>
    public int PointBudget { get => _budget; set { if (value != _budget) { _budget = value; _serial = -1; } } }
    private int _budget = 50_000;

    /// <summary>Lidar: smooth blue-to-yellow by height. Workspace: hard height bands in the terminal's neutral
    /// workspace colours (Cassette Terminal <c>ws-*</c>, docs/UI.md).</summary>
    public enum Palette { Lidar, Workspace }

    public Palette Colours
    {
        get => _palette;
        set
        {
            _palette = value;
            _serial = -1; // redraw the points (surface chunks take the new colours as they are updated)
            _ghostMaterial.AlbedoColor = value == Palette.Workspace ? WorkspaceRobot : new Color(0.3f, 0.95f, 1f);
        }
    }
    private Palette _palette = Palette.Lidar;
    private static readonly StandardMaterial3D _ghostMaterial = new() { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = new Color(0.3f, 0.95f, 1f) };

    /// <summary>Workspace bands, from the floor up: floor (ws-axis), low clutter (ws-sel), waist high (ws-dim), head
    /// high (ws-ink), above (ws-muted).</summary>
    public static readonly Color[] WorkspaceBands =
    {
        new("#3b5468"), new("#3fc6ff"), new("#ffb020"), new("#e6edf3"), new("#7c8b99"),
    };
    public static readonly float[] WorkspaceLimits = { 0.08f, 0.4f, 1.0f, 1.8f };
    /// <summary>The unit where the base station believes it is (ws-edit) and a spin scan in progress (ws-hover).</summary>
    public static readonly Color WorkspaceRobot = new("#ffd400");
    public static readonly Color WorkspacePending = new("#9ad8ff");

    private Color ColourOf(float z, float floor)
    {
        if (_palette == Palette.Lidar) return HeightColor(z, floor);
        float h = z - floor;
        for (int i = 0; i < WorkspaceLimits.Length; i++)
            if (h < WorkspaceLimits[i]) return WorkspaceBands[i];
        return WorkspaceBands[^1];
    }

    public BaseMapView(BaseStation station)
    {
        _station = station;
        Name = "BaseMap";
        _points = new MeshInstance3D { Name = "Points", MaterialOverride = _pointMaterial, CastShadow = GeometryInstance3D.ShadowCastingSetting.Off };
        _surfaceRoot = new Node3D { Name = "Surface" };
        _pending = new MeshInstance3D { Name = "PendingSpin", MaterialOverride = _pointMaterial, CastShadow = GeometryInstance3D.ShadowCastingSetting.Off };
        _ghost = BuildGhost();
    }

    /// <summary>The robot as the base station knows it (follow this when the true level is hidden).</summary>
    public Node3D Robot => _ghost;

    /// <summary>A simple robot shape: body, heading nose and leg, cyan, unshaded.</summary>
    private static Node3D BuildGhost()
    {
        StandardMaterial3D mat = _ghostMaterial;
        var g = new Node3D { Name = "BaseRobot", Visible = false };
        g.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.05f, Height = 0.1f }, MaterialOverride = mat, CastShadow = GeometryInstance3D.ShadowCastingSetting.Off });
        // nose along body +x (Godot +x)
        g.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.08f, 0.015f, 0.015f) }, Position = new Vector3(0.07f, 0, 0), MaterialOverride = mat });
        // leg down to the foot (0.11 m below the body centre when standing)
        g.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.005f, BottomRadius = 0.005f, Height = 0.11f }, Position = new Vector3(0, -0.055f, 0), MaterialOverride = mat });
        return g;
    }

    public BaseMapView() : this(null!) { }

    public override void _Ready()
    {
        AddChild(_points);
        AddChild(_surfaceRoot);
        AddChild(_pending);
        AddChild(_ghost);
        ApplyMode();
    }

    /// <summary>A new base station (robot reset): forget what was drawn.</summary>
    public void Attach(BaseStation station)
    {
        _station = station;
        _serial = -1;
        foreach (MeshInstance3D m in _chunks.Values) m.QueueFree();
        _chunks.Clear();
        _points.Mesh = null;
        _pending.Mesh = null;
        _ghost.Visible = false;
    }

    public void SetMode(Mode mode)
    {
        Shown = mode;
        ApplyMode();
    }

    public void NextMode()
    {
        Shown = (Mode)(((int)Shown + 1) % 4);
        ApplyMode();
    }

    private void ApplyMode()
    {
        _points.Visible = Shown is Mode.Points or Mode.Both;
        _surfaceRoot.Visible = Shown is Mode.Surface or Mode.Both;
        _pending.Visible = Shown != Mode.Off;
    }

    /// <summary>Height colour: dark blue on the floor to pale yellow 2 m up (a common lidar palette).</summary>
    private static Color HeightColor(float z, float floor)
    {
        float k = Mathf.Clamp((z - floor) / 2f, 0, 1);
        return new Color(0.15f + 0.85f * k, 0.35f + 0.55f * k, 0.9f - 0.5f * k);
    }

    public override void _Process(double delta)
    {
        if (_station is null) return;
        if (_station.LastFrame is PlacedFrame f)
        {
            _ghost.Visible = true;
            _ghost.Transform = new Transform3D(SimConvert.ToGodot(Mat3.FromQuat(f.Attitude)), SimConvert.ToGodot(f.Position));
        }
        if (_station.DisplaySerial == _serial) return;
        _serial = _station.DisplaySerial;
        float floor = (float)(_station.Map.FloorZ ?? 0);
        UpdatePoints(floor);
        UpdateSurface(floor);
        UpdatePending();
    }

    /// <summary>A spin scan in progress (not in the map until the whole turn is registered): orange points.</summary>
    private void UpdatePending()
    {
        IReadOnlyList<PlacedFrame> frames = _station.PendingSpin;
        if (frames.Count == 0) { _pending.Mesh = null; return; }
        var verts = new List<Vector3>();
        foreach (PlacedFrame f in frames)
            foreach (var (pt, _) in Mapper.FramePoints(f.Packet, f.Position, f.Attitude))
                verts.Add(SimConvert.ToGodot(pt));
        if (verts.Count == 0) { _pending.Mesh = null; return; }
        var colors = new Color[verts.Count];
        System.Array.Fill(colors, _palette == Palette.Workspace ? WorkspacePending : new Color(1f, 0.55f, 0.15f));
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Color] = colors;
        var mesh = new ArrayMesh();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Points, arrays);
        _pending.Mesh = mesh;
    }

    private void UpdatePoints(float floor)
    {
        PointCloud? pc = _station.DisplayPoints;
        if (pc is null || pc.Count == 0) { _points.Mesh = null; return; }
        float[] p = pc.Positions;
        Vec3 centre = _station.LastFrame is PlacedFrame f ? f.Position : Vec3.Zero;
        var verts = new List<Vector3>(System.Math.Min(pc.Count, _budget > 0 ? _budget + 64 : pc.Count));
        var colors = new List<Color>(verts.Capacity);
        foreach (int i in CloudThinning.Select(pc.Count, k => new Vec3(p[k * 3], p[k * 3 + 1], p[k * 3 + 2]), centre, _budget))
        {
            // sim (x, y, z) -> Godot (x, z, -y), see SimConvert
            verts.Add(new Vector3(p[i * 3], p[i * 3 + 2], -p[i * 3 + 1]));
            colors.Add(ColourOf(p[i * 3 + 2], floor));
        }
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        arrays[(int)Mesh.ArrayType.Color] = colors.ToArray();
        var mesh = new ArrayMesh();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Points, arrays);
        _points.Mesh = mesh;
    }

    private void UpdateSurface(float floor)
    {
        List<(int Chunk, ChunkMesh Mesh)> updates = _station.TakeChunkUpdates(out bool clearAll);
        if (clearAll)
        {
            foreach (MeshInstance3D m in _chunks.Values) m.QueueFree();
            _chunks.Clear();
        }
        foreach (var (chunk, cm) in updates)
        {
            if (!_chunks.TryGetValue(chunk, out MeshInstance3D? mi))
            {
                mi = new MeshInstance3D { Name = $"Chunk{chunk}", MaterialOverride = _surfaceMaterial };
                _surfaceRoot.AddChild(mi);
                _chunks[chunk] = mi;
            }
            mi.Mesh = BuildChunk(cm, floor);
        }
    }

    private ArrayMesh? BuildChunk(ChunkMesh cm, float floor)
    {
        int nv = cm.Triangles * 3;
        if (nv == 0) return null;
        var verts = new Vector3[nv];
        var normals = new Vector3[nv];
        var colors = new Color[nv];
        float[] p = cm.Positions;
        for (int t = 0; t < cm.Triangles; t++)
        {
            for (int c = 0; c < 3; c++)
            {
                int i = t * 9 + c * 3;
                verts[t * 3 + c] = new Vector3(p[i], p[i + 2], -p[i + 1]);
                colors[t * 3 + c] = ColourOf(p[i + 2], floor);
            }
            Vector3 n = (verts[t * 3 + 1] - verts[t * 3]).Cross(verts[t * 3 + 2] - verts[t * 3]).Normalized();
            if (n.Y < 0) n = -n; // seen from above or from the open side: good enough for a debug view
            normals[t * 3] = normals[t * 3 + 1] = normals[t * 3 + 2] = n;
        }
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts;
        arrays[(int)Mesh.ArrayType.Normal] = normals;
        arrays[(int)Mesh.ArrayType.Color] = colors;
        var mesh = new ArrayMesh();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Triangles, arrays);
        return mesh;
    }
}
