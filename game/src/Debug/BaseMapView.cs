using System.Collections.Generic;
using Godot;
using Saltopto.Base;
using Saltopto.Base.Mapping;

namespace Saltopto.Game.Debug;

/// <summary>
/// The base station's map as the operator would see it: built only from received packets. Points (cell means,
/// coloured by height) and the surface triangles from the 8x8 zone grids, both from the snapshots the base station
/// prepares (<see cref="BaseStation.DisplayPoints"/>, <see cref="BaseStation.TakeChunkUpdates"/>).
/// </summary>
public partial class BaseMapView : Node3D
{
    public enum Mode { Points, Surface, Both, Off }

    private BaseStation _station;
    private int _serial = -1;
    private readonly MeshInstance3D _points;
    private readonly Node3D _surfaceRoot;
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

    public BaseMapView(BaseStation station)
    {
        _station = station;
        Name = "BaseMap";
        _points = new MeshInstance3D { Name = "Points", MaterialOverride = _pointMaterial, CastShadow = GeometryInstance3D.ShadowCastingSetting.Off };
        _surfaceRoot = new Node3D { Name = "Surface" };
    }

    public BaseMapView() : this(null!) { }

    public override void _Ready()
    {
        AddChild(_points);
        AddChild(_surfaceRoot);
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
    }

    /// <summary>Height colour: dark blue on the floor to pale yellow 2 m up (a common lidar palette).</summary>
    private static Color HeightColor(float z, float floor)
    {
        float k = Mathf.Clamp((z - floor) / 2f, 0, 1);
        return new Color(0.15f + 0.85f * k, 0.35f + 0.55f * k, 0.9f - 0.5f * k);
    }

    public override void _Process(double delta)
    {
        if (_station is null || _station.DisplaySerial == _serial) return;
        _serial = _station.DisplaySerial;
        float floor = (float)(_station.Map.FloorZ ?? 0);
        UpdatePoints(floor);
        UpdateSurface(floor);
    }

    private void UpdatePoints(float floor)
    {
        PointCloud? pc = _station.DisplayPoints;
        if (pc is null || pc.Count == 0) { _points.Mesh = null; return; }
        var verts = new Vector3[pc.Count];
        var colors = new Color[pc.Count];
        float[] p = pc.Positions;
        for (int i = 0; i < pc.Count; i++)
        {
            // sim (x, y, z) -> Godot (x, z, -y), see SimConvert
            verts[i] = new Vector3(p[i * 3], p[i * 3 + 2], -p[i * 3 + 1]);
            colors[i] = HeightColor(p[i * 3 + 2], floor);
        }
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts;
        arrays[(int)Mesh.ArrayType.Color] = colors;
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

    private static ArrayMesh? BuildChunk(ChunkMesh cm, float floor)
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
                colors[t * 3 + c] = HeightColor(p[i + 2], floor);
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
