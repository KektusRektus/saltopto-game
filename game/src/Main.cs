using Godot;

namespace Saltopto.Game;

/// <summary>Placeholder entry scene. Proves that Godot, C# and the simulation assemblies load together.</summary>
public partial class Main : Node
{
    public override void _Ready()
    {
        GD.Print($"Saltopto boot OK (sim: {typeof(Saltopto.Sim.AssemblyMarker).Assembly.GetName().Name}, " +
                 $"base: {typeof(Saltopto.Base.AssemblyMarker).Assembly.GetName().Name})");
    }
}
