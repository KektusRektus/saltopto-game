using System.Collections.Generic;
using Godot;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;

namespace Saltopto.Game.Debug;

/// <summary>
/// The base station's laser points, drawn as one point mesh (a vertex per point, cheap to draw and to rebuild).
/// Over <see cref="Budget"/> points it thins the cloud with distance from the unit (base estimate): everything
/// within <see cref="CloudThinning.NearRange"/> m is kept, farther out every n-th point with n growing with distance.
/// </summary>
public partial class LaserCloudView : MeshInstance3D
{
    public static readonly Color Colour = new("#ff5823");
    private BaseStation? _station;
    private int _version = -1, _budget = 50_000;
    private double _wait;
    private Vec3 _center;

    /// <summary>Most points drawn (0 = all). Changing it redraws.</summary>
    public int Budget
    {
        get => _budget;
        set { _budget = value; _version = -1; }
    }

    /// <summary>Points drawn in the last rebuild, and in the map.</summary>
    public int Shown { get; private set; }

    public LaserCloudView()
    {
        Name = "LaserPoints";
        MaterialOverride = new StandardMaterial3D
        {
            ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = Colour, UsePointSize = true, PointSize = 2,
        };
        CastShadow = ShadowCastingSetting.Off;
    }

    public void Attach(BaseStation station)
    {
        _station = station;
        _version = -1;
    }

    public override void _Process(double delta)
    {
        _wait -= delta;
        if (_station is null || _wait > 0) return;
        Vec3 c = _station.LastFrame is { } f ? f.Position : Vec3.Zero;
        // redraw on new points, or when the unit moved far enough that the thinning should follow it
        bool moved = _budget > 0 && _station.Laser.Count > _budget && (c - _center).Length > 1.0;
        if (_station.Laser.Version == _version && !moved) return;
        _wait = 0.25;
        _version = _station.Laser.Version;
        _center = c;
        LaserMap map = _station.Laser;
        int n = map.Count;
        var verts = new List<Vector3>();
        foreach (int s in CloudThinning.Select(n, i => map[i], c, _budget)) verts.Add(SimConvert.ToGodot(map[s]));
        Shown = verts.Count;
        if (verts.Count == 0) { Mesh = null; return; }
        var arrays = new Godot.Collections.Array();
        arrays.Resize((int)Mesh.ArrayType.Max);
        arrays[(int)Mesh.ArrayType.Vertex] = verts.ToArray();
        var mesh = new ArrayMesh();
        mesh.AddSurfaceFromArrays(Mesh.PrimitiveType.Points, arrays);
        Mesh = mesh;
    }
}
