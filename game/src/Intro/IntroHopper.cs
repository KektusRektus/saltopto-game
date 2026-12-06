using Godot;

namespace Saltopto.Game.Intro;

/// <summary>
/// The robot in the intro: hops along a Path3D. The animation only keys <see cref="Progress"/> (0 = start of the
/// path, 1 = end); the hops themselves (count, height, how long it stands between them) are worked out here, so
/// you can move the path's points or change the numbers in the Inspector and scrub the animation to see it.
/// Uses res://models/hopper.tscn if that file exists, else a placeholder shape.
/// </summary>
[Tool]
public partial class IntroHopper : Node3D
{
    private const string ModelPath = "res://models/hopper.tscn";

    [Export] public NodePath PathNode { get; set; } = "../RobotPath";
    /// <summary>0..1 along the path (keyed in the animation).</summary>
    [Export(PropertyHint.Range, "0,1,0.001")] public float Progress { get => _progress; set { _progress = value; Place(); } }
    [Export] public int Hops { get => _hops; set { _hops = Mathf.Max(1, value); Place(); } }
    [Export] public float HopHeight { get => _height; set { _height = value; Place(); } }
    /// <summary>Share of each hop spent in the air (the rest it stands, as the real hopper does).</summary>
    [Export(PropertyHint.Range, "0.2,1,0.01")] public float AirShare { get => _air; set { _air = value; Place(); } }
    private float _progress, _height = 0.55f, _air = 0.72f;
    private int _hops = 9;
    /// <summary>Hidden once this far along: it is inside the dark door.</summary>
    [Export(PropertyHint.Range, "0,1,0.01")] public float VanishAt { get; set; } = 0.985f;

    /// <summary>A hop just ended at this point (for the landing sound).</summary>
    public event System.Action<Vector3>? Landed;

    private int _lastHop = -1;
    private bool _wasAir;

    public override void _Ready()
    {
        if (GetChildCount() == 0)
        {
            if (ResourceLoader.Exists(ModelPath) && GD.Load<PackedScene>(ModelPath) is { } scene) AddChild(scene.Instantiate());
            else AddChild(Placeholder());
        }
        Place();
    }

    private static Node3D Placeholder()
    {
        var root = new Node3D { Name = "Placeholder" };
        var metal = new StandardMaterial3D { AlbedoColor = new Color(0.32f, 0.31f, 0.29f), Metallic = 0.6f, Roughness = 0.5f };
        root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.09f, BottomRadius = 0.11f, Height = 0.22f }, Position = new Vector3(0, 0.3f, 0), MaterialOverride = metal });
        root.AddChild(new MeshInstance3D { Mesh = new CylinderMesh { TopRadius = 0.015f, BottomRadius = 0.015f, Height = 0.2f }, Position = new Vector3(0, 0.1f, 0), MaterialOverride = metal });
        var led = new StandardMaterial3D { AlbedoColor = new Color(1, 0.15f, 0.1f), EmissionEnabled = true, Emission = new Color(1, 0.1f, 0.05f), EmissionEnergyMultiplier = 3 };
        root.AddChild(new MeshInstance3D { Mesh = new SphereMesh { Radius = 0.018f, Height = 0.036f }, Position = new Vector3(0, 0.38f, -0.09f), MaterialOverride = led });
        root.AddChild(new OmniLight3D { Position = new Vector3(0, 0.4f, -0.12f), LightColor = new Color(1, 0.2f, 0.1f), LightEnergy = 0.6f, OmniRange = 1.2f });
        return root;
    }

    private void Place()
    {
        if (!IsInsideTree() || GetNodeOrNull<Path3D>(PathNode) is not { Curve: { } curve } path || curve.PointCount < 2) return;
        float length = curve.GetBakedLength();
        float t = Mathf.Clamp(Progress, 0, 1) * Hops;
        int hop = Mathf.Min((int)t, Hops - 1);
        float local = t - hop, u = Mathf.Min(1, local / AirShare);
        bool air = local < AirShare && Progress < 1;
        float along = (hop + u) / Hops;
        Vector3 p = path.ToGlobal(curve.SampleBaked(along * length));
        Vector3 ahead = path.ToGlobal(curve.SampleBaked(Mathf.Min(1, along + 0.01f) * length));
        p.Y += air ? HopHeight * 4 * u * (1 - u) : 0;
        GlobalPosition = p;
        Vector3 dir = ahead - p;
        dir.Y = 0;
        if (dir.LengthSquared() > 1e-6) GlobalRotation = new Vector3(0, Mathf.Atan2(-dir.X, -dir.Z), 0);
        Visible = Progress < VanishAt;
        if (Engine.IsEditorHint()) return;
        if (_wasAir && !air && hop >= _lastHop && Visible) Landed?.Invoke(GlobalPosition);
        _wasAir = air;
        _lastHop = hop;
    }
}
