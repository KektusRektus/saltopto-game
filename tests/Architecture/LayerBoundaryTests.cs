using System;
using System.Linq;
using System.Reflection;
using Xunit;

namespace Saltopto.Tests.Architecture;

/// <summary>
/// Guards the layer rules from docs/ARCHITECTURE.md at the compiled-assembly level.
/// Project references already enforce them; these tests fail loudly if someone adds a forbidden reference.
/// </summary>
public class LayerBoundaryTests
{
    private static readonly Assembly Sim = typeof(Saltopto.Sim.World).Assembly;
    private static readonly Assembly Numerics = typeof(Saltopto.Sim.Numerics.Rng).Assembly;
    private static readonly Assembly Protocol = typeof(Saltopto.Sim.Protocol.AssemblyMarker).Assembly;
    private static readonly Assembly Base = typeof(Saltopto.Base.AssemblyMarker).Assembly;

    private static string[] ReferencedNames(Assembly assembly) =>
        assembly.GetReferencedAssemblies().Select(a => a.Name ?? string.Empty).ToArray();

    private static bool IsGodot(string name) => name.StartsWith("Godot", StringComparison.OrdinalIgnoreCase);

    [Fact]
    public void Sim_does_not_reference_Godot()
    {
        Assert.DoesNotContain(ReferencedNames(Sim), IsGodot);
    }

    [Fact]
    public void Numerics_references_nothing_from_Saltopto_or_Godot()
    {
        var names = ReferencedNames(Numerics);
        Assert.DoesNotContain(names, IsGodot);
        Assert.DoesNotContain(names, n => n.StartsWith("Saltopto", StringComparison.Ordinal));
    }

    [Fact]
    public void Protocol_references_only_Numerics()
    {
        var names = ReferencedNames(Protocol);
        Assert.DoesNotContain(names, IsGodot);
        Assert.All(names.Where(n => n.StartsWith("Saltopto", StringComparison.Ordinal)), n => Assert.Equal("Saltopto.Numerics", n));
    }

    [Fact]
    public void Base_does_not_reference_Sim_or_Godot()
    {
        var names = ReferencedNames(Base);
        Assert.DoesNotContain("Saltopto.Sim", names);
        Assert.DoesNotContain(names, IsGodot);
    }

    [Fact]
    public void Base_only_sees_Protocol()
    {
        // The compiler only records references that are actually used, so an empty list is fine too.
        var saltopto = ReferencedNames(Base).Where(n => n.StartsWith("Saltopto", StringComparison.Ordinal)).ToArray();
        Assert.All(saltopto, n => Assert.Contains(n, new[] { "Saltopto.Sim.Protocol", "Saltopto.Numerics" }));
    }
}
