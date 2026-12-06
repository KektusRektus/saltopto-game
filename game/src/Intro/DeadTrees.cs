using Godot;

namespace Saltopto.Game.Intro;

/// <summary>
/// Scatters dead, shell-stripped trees over the field around the APC: a bare trunk, a few broken limbs, some snapped
/// off short. Change the numbers in the Inspector and the trees are rebuilt in the editor at once. A tree model at
/// res://models/dead_tree.tscn, if it exists, is used instead of the generated shapes (scaled and turned randomly).
/// </summary>
[Tool]
public partial class DeadTrees : Node3D
{
    private const string ModelPath = "res://models/dead_tree.tscn";

    [Export] public int Count { get => _count; set { _count = value; Rebuild(); } }
    [Export] public int Seed { get => _seed; set { _seed = value; Rebuild(); } }
    /// <summary>Trees stand between these distances from this node [m].</summary>
    [Export] public float InnerRadius { get => _inner; set { _inner = value; Rebuild(); } }
    [Export] public float OuterRadius { get => _outer; set { _outer = value; Rebuild(); } }
    /// <summary>No trees in a strip this wide along -Z (the view to the bunker) [m].</summary>
    [Export] public float ClearStrip { get => _strip; set { _strip = value; Rebuild(); } }
    [Export] public Color Bark { get => _bark; set { _bark = value; Rebuild(); } }

    private int _count = 46, _seed = 3;
    private float _inner = 6, _outer = 45, _strip = 7;
    private Color _bark = new(0.16f, 0.14f, 0.12f);

    public override void _Ready() => Rebuild();

    private void Rebuild()
    {
        if (!IsInsideTree()) return;
        foreach (Node c in GetChildren()) { RemoveChild(c); c.QueueFree(); }
        var rng = new RandomNumberGenerator { Seed = (ulong)_seed };
        var bark = new StandardMaterial3D { AlbedoColor = _bark, Roughness = 1 };
        PackedScene? model = ResourceLoader.Exists(ModelPath) ? GD.Load<PackedScene>(ModelPath) : null;
        for (int placed = 0, tries = 0; placed < _count && tries < _count * 20; tries++)
        {
            float a = rng.RandfRange(0, Mathf.Tau), r = Mathf.Sqrt(rng.RandfRange(_inner * _inner, _outer * _outer));
            var at = new Vector3(Mathf.Cos(a) * r, 0, Mathf.Sin(a) * r);
            if (at.Z < 0 && Mathf.Abs(at.X) < _strip / 2) continue;
            Node3D tree = model?.Instantiate<Node3D>() ?? Tree(rng, bark);
            tree.Position = at;
            tree.Rotation = new Vector3(rng.RandfRange(-0.08f, 0.08f), rng.RandfRange(0, Mathf.Tau), rng.RandfRange(-0.12f, 0.12f));
            if (model is not null) tree.Scale = Vector3.One * rng.RandfRange(0.7f, 1.3f);
            AddChild(tree);
            placed++;
        }
    }

    private static Node3D Tree(RandomNumberGenerator rng, Material bark)
    {
        var root = new Node3D { Name = "DeadTree" };
        bool snapped = rng.Randf() < 0.35f;
        float h = snapped ? rng.RandfRange(1.2f, 3f) : rng.RandfRange(4f, 8f), r = rng.RandfRange(0.12f, 0.25f);
        root.AddChild(new MeshInstance3D
        {
            Mesh = new CylinderMesh { TopRadius = snapped ? r * 0.8f : r * 0.25f, BottomRadius = r, Height = h, RadialSegments = 6, Rings = 1 },
            Position = new Vector3(0, h / 2, 0), MaterialOverride = bark,
        });
        if (snapped) return root;
        int limbs = rng.RandiRange(2, 5);
        for (int i = 0; i < limbs; i++)
        {
            float y = h * rng.RandfRange(0.45f, 0.9f), len = rng.RandfRange(0.6f, 2.0f) * (1.1f - y / h);
            var pivot = new Node3D { Position = new Vector3(0, y, 0), Rotation = new Vector3(0, rng.RandfRange(0, Mathf.Tau), rng.RandfRange(0.5f, 1.2f)) };
            pivot.AddChild(new MeshInstance3D
            {
                Mesh = new CylinderMesh { TopRadius = 0.02f, BottomRadius = r * 0.35f, Height = len, RadialSegments = 5, Rings = 1 },
                Position = new Vector3(0, len / 2, 0), MaterialOverride = bark,
            });
            root.AddChild(pivot);
        }
        return root;
    }
}
