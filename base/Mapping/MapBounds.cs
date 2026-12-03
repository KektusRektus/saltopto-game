namespace Saltopto.Base.Mapping;

/// <summary>
/// The volume the base station maps: a square of <paramref name="Size"/> metres starting at
/// (<paramref name="Origin"/>, <paramref name="Origin"/>) and <paramref name="Height"/> metres up from
/// <paramref name="ZOrigin"/>. Configuration the operator knows (the size of the site), not ground truth.
/// The reference takes x/y from the terrain (<c>ter.o, ter.size</c>) and z from -0.6 m, 7.2 m high.
/// </summary>
public readonly record struct MapBounds(double Origin, double Size, double ZOrigin = -0.6, double Height = 7.2)
{
    /// <summary>The bunker sites: 24 m square centred on the origin (BunkerGenerator's terrain).</summary>
    public static MapBounds Bunker => new(-12, 24);
}
