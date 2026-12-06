using Godot;
using Saltopto.Base;

namespace Saltopto.Game.Debug;

/// <summary>The base station's laser points (3 mm cells) as small red boxes, redrawn at most 4× a second.</summary>
public partial class LaserCloudView : MultiMeshInstance3D
{
    /// <summary>Most points drawn (beyond that every n-th).</summary>
    public const int MaxShown = 250_000;
    public static readonly Color Colour = new("#ff5823");

    private BaseStation? _station;
    private int _version = -1;
    private double _wait;

    public LaserCloudView()
    {
        Name = "LaserPoints";
        Multimesh = new MultiMesh
        {
            TransformFormat = MultiMesh.TransformFormatEnum.Transform3D,
            Mesh = new BoxMesh { Size = new Vector3(0.006f, 0.006f, 0.006f) },
        };
        MaterialOverride = new StandardMaterial3D { ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, AlbedoColor = Colour };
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
        if (_station is null || _wait > 0 || _station.Laser.Version == _version) return;
        _wait = 0.25;
        _version = _station.Laser.Version;
        var map = _station.Laser;
        int n = map.Count, step = n / MaxShown + 1, shown = (n + step - 1) / step;
        var buf = new float[shown * 12];
        for (int s = 0, k = 0; s < n && k < shown; s += step, k++)
        {
            Vector3 p = SimConvert.ToGodot(map[s]);
            int o = k * 12;
            buf[o] = 1; buf[o + 3] = p.X;
            buf[o + 5] = 1; buf[o + 7] = p.Y;
            buf[o + 10] = 1; buf[o + 11] = p.Z;
        }
        Multimesh.InstanceCount = shown;
        if (shown > 0) Multimesh.Buffer = buf;
    }
}
