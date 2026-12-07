using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>Decides where a foot may go: the ground point at or near the wanted spot, or null if there is no safe
/// ground there (no data, too steep, a hole, a no-step zone).</summary>
public interface IFootholds
{
    Vec3? Choose(Vec2 wanted, Vec3 from);
}

/// <summary>
/// Simulation-only footholds from the true terrain: any spot is fine, its height is the true ground height. With
/// <paramref name="forbidden"/> it refuses spots (tests: a planner that knows where the pits are). The game will use
/// footholds planned by the base station from its map instead.
/// </summary>
public sealed class TerrainFootholds : IFootholds
{
    private readonly ITerrain _terrain;
    private readonly Func<Vec2, bool>? _forbidden;

    public TerrainFootholds(ITerrain terrain, Func<Vec2, bool>? forbidden = null)
    {
        _terrain = terrain;
        _forbidden = forbidden;
    }

    public Vec3? Choose(Vec2 wanted, Vec3 from)
    {
        if (_forbidden?.Invoke(wanted) == true) return null;
        return new Vec3(wanted.X, wanted.Y, _terrain.TopAt(wanted.X, wanted.Y));
    }
}
