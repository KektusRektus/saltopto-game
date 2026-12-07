using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;

namespace Saltopto.Sim.Play;

/// <summary>Difficulty of a run: how many Things live in the bunker and how dangerous each one is.</summary>
public sealed record Difficulty(string Name, int Things, ThingParams Thing)
{
    public static readonly Difficulty Calm = new("Calm", 1, new ThingParams(Speed: 0.75, Cooldown: 1.6));
    public static readonly Difficulty Normal = new("Normal", 1, new ThingParams());
    public static readonly Difficulty Hard = new("Hard", 2, new ThingParams(Speed: 1.15, Cooldown: 0.7));
    public static readonly Difficulty Dread = new("Dread", 3, new ThingParams(Speed: 1.3, Cooldown: 0.5));
    public static readonly Difficulty[] All = { Calm, Normal, Hard, Dread };
}

/// <summary>How much of the bunker came down.</summary>
public sealed record DebrisLevel(string Name, double Factor)
{
    public static readonly DebrisLevel Light = new("Light", 0.35);
    public static readonly DebrisLevel Normal = new("Normal", 1.0);
    public static readonly DebrisLevel Heavy = new("Heavy", 2.2);
    public static readonly DebrisLevel[] All = { Light, Normal, Heavy };
}

/// <summary>How many rebar pits are dug into the floor.</summary>
public sealed record PitLevel(string Name, int Count)
{
    public static readonly PitLevel None = new("None", 0);
    public static readonly PitLevel Few = new("Few", 1);
    public static readonly PitLevel Many = new("Many", 3);
    public static readonly PitLevel[] All = { None, Few, Many };
}

/// <summary>Which unit goes in: the hopper (fast, loud, a laser) or the walker (slow, quiet, stable, 8 relays).</summary>
public sealed record UnitKind(string Name, bool Walker)
{
    public static readonly UnitKind Hopper = new("Hopper", false);
    public static readonly UnitKind Quadruped = new("Walker", true);
    public static readonly UnitKind[] All = { Hopper, Quadruped };
}

/// <summary>Rooms per side of the bunker grid.</summary>
public sealed record BunkerSize(string Name, int Rooms)
{
    public static readonly BunkerSize Small = new("Small", 4);
    public static readonly BunkerSize Medium = new("Medium", 5);
    public static readonly BunkerSize Large = new("Large", 7);
    public static readonly BunkerSize[] All = { Small, Medium, Large };
}

/// <summary>Everything the Play menu chooses for one run. The three settings are independent of each other.
/// Passed explicitly from the menu to the game (no global state).</summary>
public sealed record PlaySetup(int Seed, Difficulty Difficulty, DebrisLevel Debris, BunkerSize Size)
{
    /// <summary>Rebar pits (an init property so older call sites keep working).</summary>
    public PitLevel Pits { get; init; } = PitLevel.Few;
    /// <summary>The unit sent in.</summary>
    public UnitKind Unit { get; init; } = UnitKind.Hopper;

    public static PlaySetup Default(int seed = 1) => new(seed, Difficulty.Normal, DebrisLevel.Normal, BunkerSize.Medium);

    public BunkerOptions Bunker => new(Size.Rooms, Debris.Factor, Pits.Count);
}
