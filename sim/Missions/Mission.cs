using System;
using System.Collections.Generic;
using Saltopto.Sim.Creatures;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots;

namespace Saltopto.Sim.Missions;

public enum MissionResult { Running, Complete, Failed }

/// <summary>One objective: text, done, progress 0..1 and a short progress note.</summary>
public sealed record Objective(string Text, bool Done, double Progress, string Note);

/// <summary>What the base station has (the mission never reads it directly: the game passes it in, so the rules stay
/// in the simulation and the base station never sees the truth).</summary>
/// <param name="MappedFloorArea">Floor area the base station's map covers [m²].</param>
/// <param name="LaserPointsIn">Laser cells inside a box (min, max corners) of the base station's map.</param>
/// <param name="MapCellsIn">dToF map cells inside a box (a walker has no laser: it maps the cabinet with its dToF).</param>
public sealed record MissionEvidence(double MappedFloorArea, Func<Vec3, Vec3, int> LaserPointsIn, Func<Vec3, Vec3, int>? MapCellsIn = null);

/// <summary>
/// The VS1 mission: find the cabinet somewhere deep in the bunker and sweep it with the laser (a unit without a laser:
/// map it with the dToF), and map enough floor.
/// Fails when the battery is flat or the Thing has hit the unit <see cref="MaxContacts"/> times. Not in the reference.
/// </summary>
public sealed class Mission
{
    public const double AreaGoal = 40;
    public const int LaserGoal = 600;
    /// <summary>dToF map cells (5 cm) on the cabinet a unit without a laser must bring back.</summary>
    public const int MapCellGoal = 40;
    public const int MaxContacts = 3;
    /// <summary>How far laser points may sit outside the cabinet and still count [m] (the map drifts a little).</summary>
    public const double LaserMargin = 0.12;
    public static readonly Vec3 CabinetSize = new(0.5, 0.35, 0.7);

    private readonly int _prim;
    private readonly string _scanner;
    private readonly Terrain _terrain;

    /// <param name="rng">Placement only (a robot reset keeps the same cabinet: reuses its prim).</param>
    /// <param name="laser">The unit carries a laser or a lidar (false: the cabinet is mapped with the dToF instead).</param>
    /// <param name="scanner">What the briefing calls it ("laser", "lidar").</param>
    public Mission(BunkerLevel level, Rng rng, bool laser = true, string scanner = "laser")
    {
        Laser = laser;
        _scanner = scanner;
        _terrain = level.Terrain;
        var far = new List<Room>();
        foreach (Room rm in level.Rooms)
            if (rm.Big && MathUtil.Hypot(rm.Center.X - level.Spawn.X, rm.Center.Y - level.Spawn.Y) > 10) far.Add(rm);
        if (far.Count == 0)
            foreach (Room rm in level.Rooms)
                if (rm.I != level.Rooms[level.StartRoom].I || rm.J != level.Rooms[level.StartRoom].J) far.Add(rm);
        Room room = far[(int)Math.Floor(rng.NextDouble() * far.Count)];
        Vec2 at = FreeSpot(level, room.Center);
        double yaw = rng.NextDouble() * Math.PI;
        var c = new Vec3(at.X, at.Y, _terrain.Height(at.X, at.Y) + CabinetSize.Z / 2);
        _prim = -1;
        for (int i = 0; i < _terrain.Prims.Count; i++)
            if (_terrain.Prims[i].Kind == "cabinet") { _prim = i; break; }
        if (_prim < 0) _prim = _terrain.AddBox(c, CabinetSize, Materials.PaintedSteel, "cabinet", yaw);
        Cabinet = _terrain.Prims[_prim].Bounds;
        Vec2 d = new(at.X - level.Base.X, at.Y - level.Base.Y);
        Hint = $"{MathUtil.JsRound(d.Length / 2) * 2:F0} m {Compass(Math.Atan2(d.Y, d.X))} of the entry";
    }

    /// <summary>The cabinet is swept with the laser (false: mapped with the dToF).</summary>
    public bool Laser { get; }
    /// <summary>The cabinet's box (truth).</summary>
    public Aabb Cabinet { get; }
    /// <summary>What the briefing says: rough distance and direction from the entry.</summary>
    public string Hint { get; }
    public MissionResult Result { get; private set; }
    public string? FailReason { get; private set; }
    public double? EndTime { get; private set; }
    public IReadOnlyList<Objective> Objectives { get; private set; } = Array.Empty<Objective>();

    private static string Compass(double a)
    {
        string[] n = { "east", "north-east", "north", "north-west", "west", "south-west", "south", "south-east" };
        int k = (int)Math.Floor((a / (Math.PI / 4)) + 0.5);
        return n[((k % 8) + 8) % 8];
    }

    /// <summary>An open spot near <paramref name="c"/> where the cabinet stands clear of walls and furniture.</summary>
    private Vec2 FreeSpot(BunkerLevel level, Vec2 c)
    {
        for (double r = 0; r < 2.5; r += 0.25)
            for (int k = 0; k < Math.Max(1, (int)(r * 12)); k++)
            {
                double a = k * Math.Tau / Math.Max(1, (int)(r * 12));
                var p = new Vec2(c.X + Math.Cos(a) * r, c.Y + Math.Sin(a) * r);
                bool clear = true;
                for (double dx = -0.45; dx <= 0.45 && clear; dx += 0.15)
                    for (double dy = -0.45; dy <= 0.45 && clear; dy += 0.15)
                    {
                        double z = _terrain.Height(p.X + dx, p.Y + dy);
                        clear = !_terrain.SolidAt(new Vec3(p.X + dx, p.Y + dy, z + 0.3)) && Math.Abs(z) < 0.05; // not on a heap, not over a pit
                    }
                if (clear) return p;
            }
        return c;
    }

    /// <summary>Checks the objectives and the failure states (call a few times a second).</summary>
    public void Update(double time, IRobot unit, IReadOnlyList<Thing> things, MissionEvidence seen)
    {
        if (Result != MissionResult.Running) return;
        Aabb b = Cabinet;
        var max = new Vec3(b.X1 + LaserMargin, b.Y1 + LaserMargin, b.Z1 + LaserMargin);
        // laser points may sit a little below the cabinet's foot; dToF cells there would be the floor
        int pts = Laser
            ? seen.LaserPointsIn(new Vec3(b.X0 - LaserMargin, b.Y0 - LaserMargin, b.Z0 - LaserMargin), max)
            : seen.MapCellsIn?.Invoke(new Vec3(b.X0 - LaserMargin, b.Y0 - LaserMargin, b.Z0 + 0.06), max) ?? 0;
        int goal = Laser ? LaserGoal : MapCellGoal;
        bool scanned = pts >= goal, mapped = seen.MappedFloorArea >= AreaGoal;
        Objectives = new[]
        {
            Laser
                ? new Objective($"Find the cabinet ({Hint}) and sweep it with the {_scanner}", scanned, Math.Min(1, (double)pts / goal), $"{pts}/{goal} pts")
                : new Objective($"Find the cabinet ({Hint}) and map it with the dToF", scanned, Math.Min(1, (double)pts / goal), $"{pts}/{goal} cells"),
            new Objective($"Map {AreaGoal:F0} m² of floor", mapped, Math.Min(1, seen.MappedFloorArea / AreaGoal), $"{seen.MappedFloorArea:F0}/{AreaGoal:F0} m²"),
        };
        int contacts = 0;
        foreach (Thing th in things) contacts += th.Attacks;
        if (scanned && mapped) End(MissionResult.Complete, null, time);
        else if (!unit.Armed && unit.Battery.Soc <= 0.001) End(MissionResult.Failed, "Battery flat: the unit is dark", time);
        else if (contacts >= MaxContacts) End(MissionResult.Failed, "Unit lost: something got to it", time);
        else if (unit.Trapped) End(MissionResult.Failed, "Unit lost: caught in a rebar pit", time);
    }

    private void End(MissionResult r, string? why, double time)
    {
        Result = r;
        FailReason = why;
        EndTime = time;
    }
}
