using System;
using System.Collections.Generic;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Levels;

/// <summary>A room of the bunker layout (5x5 grid of 4 m cells).</summary>
/// <param name="I">Grid column.</param>
/// <param name="J">Grid row.</param>
/// <param name="Center">Room centre [m].</param>
/// <param name="Width">Extent along x [m].</param>
/// <param name="Depth">Extent along y [m] (<c>h</c> in the reference).</param>
/// <param name="Big">Big rooms get furniture; small ones are just junctions.</param>
public sealed record Room(int I, int J, Vec2 Center, double Width, double Depth, bool Big);

/// <summary>Standing water: an ellipse on the floor (the heightfield is lowered and set to water).</summary>
public sealed record Puddle(Vec3 Center, double RadiusX, double RadiusY);

/// <summary>A text marker in the level (e.g. "way in").</summary>
public sealed record LevelLabel(string Text, Vec3 Position);

/// <summary>A hole in the floor full of rebar (not in the reference): <paramref name="HalfX"/> × <paramref name="HalfY"/>
/// half sizes [m], <paramref name="Depth"/> below the floor [m]. A robot that drops in is caught in the bars.</summary>
public sealed record Pit(Vec2 Center, double HalfX, double HalfY, double Depth)
{
    public bool Contains(double x, double y, double margin = 0) =>
        Math.Abs(x - Center.X) < HalfX + margin && Math.Abs(y - Center.Y) < HalfY + margin;
}

/// <summary>A generated bunker: geometry plus the layout facts the game needs (rooms, spawn, open cells).</summary>
public sealed class BunkerLevel
{
    public required int Seed { get; init; }
    public required Terrain Terrain { get; init; }
    /// <summary>Walkable 0.25 m cells (row-major, <see cref="OpenN"/> per side); true = carved out.</summary>
    public required bool[] Open { get; init; }
    public required int OpenN { get; init; }
    /// <summary>Open-cell size [m].</summary>
    public required double OpenCell { get; init; }
    public required IReadOnlyList<Room> Rooms { get; init; }
    public required int StartRoom { get; init; }
    /// <summary>Where the robot is dropped in.</summary>
    public required Vec2 Spawn { get; init; }
    /// <summary>The entry point (way in / way out).</summary>
    public required Vec2 Base { get; init; }
    public required IReadOnlyList<Puddle> Puddles { get; init; }
    public required IReadOnlyList<LevelLabel> Labels { get; init; }
    /// <summary>Rebar pits (none in the reference bunker).</summary>
    public IReadOnlyList<Pit> Pits { get; init; } = Array.Empty<Pit>();
}

/// <summary>
/// Procedural bunker: 5x5 grid of rooms, a random maze of L-shaped corridors with a few loops, walls around every
/// carved cell, a ceiling, then furniture, rubble, puddles and pipes. Reference: <c>Terrain.genBunker(seed)</c>.
/// </summary>
/// <summary>Layout options of a generated bunker (not in the reference; the defaults reproduce it exactly).</summary>
/// <param name="Rooms">Rooms per side of the square grid (4 m cells).</param>
/// <param name="Debris">Scales the chance of fallen ceiling slabs and rubble heaps per room (1 = reference).</param>
/// <param name="Pits">Rebar pits to dig (from their own random stream, so the rest of the bunker is the same).</param>
public sealed record BunkerOptions(int Rooms = 5, double Debris = 1.0, int Pits = 0)
{
    /// <summary>Side of the terrain square [m]: the room grid plus a 2 m margin all round.</summary>
    public double Size => Rooms * 4.0 + 4;
}

public static class BunkerGenerator
{
    /// <summary>Wall height [m].</summary>
    public const double WallHeight = 2.4;

    public static BunkerLevel Generate(int seed, double size = 24, double resolution = 0.05) =>
        Generate(seed, new BunkerOptions(), size, resolution);

    public static BunkerLevel Generate(int seed, BunkerOptions options, double? size = null, double resolution = 0.05) =>
        Build(seed, options, size ?? options.Size, resolution);

    private static BunkerLevel Build(int seed, BunkerOptions options, double size, double resolution)
    {
        var ter = new Terrain(size, resolution);
        var rng = new Rng(unchecked(seed * 7919 + 13));
        int N = ter.N;
        double res = ter.Resolution, o = ter.Origin, S = ter.Size;
        float[] hf = ter.Heights;
        byte[] mf = ter.Materials;

        // Floor: concrete with a few millimetres of unevenness.
        var nz = new ValueNoise(rng);
        for (int iy = 0; iy < N; iy++)
            for (int ix = 0; ix < N; ix++)
            {
                int k = ter.Index(ix, iy);
                double x = o + ix * res, y = o + iy * res;
                hf[k] = (float)(0.01 + (nz.Sample(x * 5, y * 5) - 0.5) * 0.008);
                mf[k] = Levels.Materials.ConcreteFloor;
            }

        // Open space on a 0.25 m grid.
        const double g = 0.25;
        int n = (int)MathUtil.JsRound(S / g);
        var open = new bool[n * n];
        (int I, int J) CellAt(double x, double y) => ((int)Math.Floor((x - o) / g), (int)Math.Floor((y - o) / g));
        void Carve(double x0, double y0, double x1, double y1)
        {
            var (i0, j0) = CellAt(Math.Min(x0, x1), Math.Min(y0, y1));
            var (i1, j1) = CellAt(Math.Max(x0, x1), Math.Max(y0, y1));
            for (int j = Math.Max(1, j0); j <= Math.Min(n - 2, j1); j++)
                for (int i = Math.Max(1, i0); i <= Math.Min(n - 2, i1); i++)
                    open[j * n + i] = true;
        }

        // Rooms on a square grid (5x5 in the reference) of 4 m cells.
        const double C = 4.0;
        int nc = options.Rooms;
        double off = -nc * C / 2;
        double Cen(int a) => off + (a + 0.5) * C;
        var rooms = new List<Room>();
        for (int j = 0; j < nc; j++)
            for (int i = 0; i < nc; i++)
            {
                bool big = rng.NextDouble() < 0.72;
                double w = big ? 1.8 + rng.NextDouble() * 1.7 : 1.1;
                double h = big ? 1.8 + rng.NextDouble() * 1.7 : 1.1;
                double cx = Cen(i) + (rng.NextDouble() - 0.5) * (C - w - 0.4) * 0.5;
                double cy = Cen(j) + (rng.NextDouble() - 0.5) * (C - h - 0.4) * 0.5;
                rooms.Add(new Room(i, j, new Vec2(cx, cy), w, h, big));
                Carve(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2);
            }
        Room R(int i, int j) => rooms[j * nc + i];

        // Maze over the room grid (randomised depth-first search), then a few extra links for loops.
        var seen = new bool[nc * nc];
        var edges = new List<((int I, int J) A, (int I, int J) B)>();
        var start = (I: 0, J: (int)Math.Floor(rng.NextDouble() * nc));
        var stack = new List<(int I, int J)> { start };
        seen[start.J * nc + start.I] = true;
        var nb = new List<(int I, int J)>(4);
        while (stack.Count > 0)
        {
            var (ci, cj) = stack[^1];
            nb.Clear();
            foreach (var (a, b) in new[] { (1, 0), (-1, 0), (0, 1), (0, -1) })
            {
                int ii = ci + a, jj = cj + b;
                if (ii >= 0 && jj >= 0 && ii < nc && jj < nc && !seen[jj * nc + ii]) nb.Add((ii, jj));
            }
            if (nb.Count == 0)
            {
                stack.RemoveAt(stack.Count - 1);
                continue;
            }
            var next = nb[(int)Math.Floor(rng.NextDouble() * nb.Count)];
            seen[next.J * nc + next.I] = true;
            edges.Add(((ci, cj), next));
            stack.Add(next);
        }
        for (int j = 0; j < nc; j++)
            for (int i = 0; i < nc; i++)
            {
                if (i + 1 < nc && rng.NextDouble() < 0.18) edges.Add(((i, j), (i + 1, j)));
                if (j + 1 < nc && rng.NextDouble() < 0.18) edges.Add(((i, j), (i, j + 1)));
            }
        foreach (var (ea, eb) in edges)
        {
            Room A = R(ea.I, ea.J), B = R(eb.I, eb.J);
            double wd = 0.5 + rng.NextDouble() * 0.3;
            // L-shaped corridor: along x at A's y, then along y at B's x.
            Carve(A.Center.X, A.Center.Y - wd, B.Center.X, A.Center.Y + wd);
            Carve(B.Center.X - wd, A.Center.Y - wd, B.Center.X + wd, B.Center.Y + wd);
        }

        // Walls: every closed cell touching open space, merged into boxes (row runs extended downwards).
        var wall = new bool[n * n];
        for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++)
            {
                if (open[j * n + i]) continue;
                bool touch = false;
                for (int b = -1; b <= 1 && !touch; b++)
                    for (int a = -1; a <= 1; a++)
                    {
                        int ii = i + a, jj = j + b;
                        if (ii >= 0 && jj >= 0 && ii < n && jj < n && open[jj * n + ii]) { touch = true; break; }
                    }
                wall[j * n + i] = touch;
            }
        var used = new bool[n * n];
        for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++)
            {
                if (!wall[j * n + i] || used[j * n + i]) continue;
                int i1 = i;
                while (i1 + 1 < n && wall[j * n + i1 + 1] && !used[j * n + i1 + 1]) i1++;
                int j1 = j;
                while (true)
                {
                    int jj = j1 + 1;
                    if (jj >= n) break;
                    bool ok = true;
                    for (int a = i; a <= i1; a++)
                        if (!wall[jj * n + a] || used[jj * n + a]) { ok = false; break; }
                    if (!ok) break;
                    j1 = jj;
                }
                for (int b = j; b <= j1; b++)
                    for (int a = i; a <= i1; a++)
                        used[b * n + a] = true;
                ter.AddAabb(o + i * g, o + j * g, 0, o + (i1 + 1) * g, o + (j1 + 1) * g, WallHeight, Levels.Materials.Concrete, "wall");
            }
        ter.AddAabb(o, o, WallHeight, o + S, o + S, WallHeight + 0.25, Levels.Materials.Concrete, "ceiling");

        // Furnishing of the dead.
        Vec2 InRoom(Room rm, double m)
        {
            double x = rm.Center.X + (rng.NextDouble() - 0.5) * (rm.Width - 2 * m);
            double y = rm.Center.Y + (rng.NextDouble() - 0.5) * (rm.Depth - 2 * m);
            return new Vec2(x, y);
        }
        Room startRoom = R(start.I, start.J);
        var puddles = new List<Puddle>();
        foreach (Room rm in rooms)
        {
            if (!rm.Big || ReferenceEquals(rm, startRoom)) continue;
            double roll = rng.NextDouble();
            if (roll < 0.35)
            {
                int n2 = 1 + (int)Math.Floor(rng.NextDouble() * 3);
                for (int q = 0; q < n2; q++)
                {
                    Vec2 p = InRoom(rm, 0.45);
                    double sz = 0.35 + rng.NextDouble() * 0.25;
                    ter.AddBox(new(p.X, p.Y, sz / 2), new(sz, sz, sz), Levels.Materials.Wood, "crate", rng.NextDouble() * 3);
                }
            }
            if (rng.NextDouble() < 0.35)
            {
                Vec2 p = InRoom(rm, 0.4);
                ter.AddCylinder(new(p.X, p.Y, 0.44), new(0, 0, 1), 0.29, 0.88, Levels.Materials.RustySteel, "barrel");
                if (rng.NextDouble() < 0.5)
                    ter.AddCylinder(new(p.X + 0.6, p.Y + 0.1, 0.3), new(1, 0.2, 0), 0.29, 0.88, Levels.Materials.PaintedSteel, "barrel");
            }
            if (rng.NextDouble() < 0.3) // a bunk bed frame
            {
                Vec2 p = InRoom(rm, 0.6);
                double yaw = rng.NextDouble() < 0.5 ? 0 : Math.PI / 2;
                ter.AddBox(new(p.X, p.Y, 0.42), new(1.9, 0.8, 0.05), Levels.Materials.PaintedSteel, "bed", yaw);
                ter.AddBox(new(p.X, p.Y, 1.2), new(1.9, 0.8, 0.05), Levels.Materials.PaintedSteel, "bed", yaw);
            }
            if (rng.NextDouble() < 0.3 * options.Debris) // part of the ceiling came down
            {
                Vec2 p = InRoom(rm, 0.5);
                ter.AddBox(new(p.X, p.Y, 0.25), new(1.2, 0.9, 0.12), Levels.Materials.Concrete, "slab", rng.NextDouble() * 3, 0.35, 0.1);
                StampRubble(ter, p.X + 0.4, p.Y - 0.3, 0.45, 0.18, rng);
            }
            if (rng.NextDouble() < 0.4 * options.Debris)
            {
                Vec2 p = InRoom(rm, 0.4);
                double r = 0.3 + rng.NextDouble() * 0.3;
                double height = 0.08 + rng.NextDouble() * 0.12;
                StampRubble(ter, p.X, p.Y, r, height, rng);
            }
            if (rng.NextDouble() < 0.3) // standing water
            {
                Vec2 p = InRoom(rm, 0.6);
                double rx = 0.35 + rng.NextDouble() * 0.4, ry = 0.3 + rng.NextDouble() * 0.3;
                for (int iy = 0; iy < N; iy++)
                    for (int ix = 0; ix < N; ix++)
                    {
                        double px = o + ix * res, py = o + iy * res;
                        double ex = (px - p.X) / rx, ey = (py - p.Y) / ry, d = ex * ex + ey * ey;
                        if (d < 1)
                        {
                            int k = ter.Index(ix, iy);
                            hf[k] = (float)(hf[k] - 0.03 * (1 - d));
                            mf[k] = Levels.Materials.Water;
                        }
                    }
                puddles.Add(new Puddle(new Vec3(p.X, p.Y, 0.0), rx, ry));
            }
            if (rng.NextDouble() < 0.5) // a pipe along the ceiling
            {
                bool alongX = rm.Width > rm.Depth;
                ter.AddCylinder(new(rm.Center.X, rm.Center.Y, 2.1), alongX ? new(1, 0, 0) : new(0, 1, 0),
                    0.05 + rng.NextDouble() * 0.04, (alongX ? rm.Width : rm.Depth) + 2, Levels.Materials.RustySteel, "pipe");
            }
        }

        var pits = DigPits(ter, open, n, g, rooms, startRoom, options.Pits, seed);
        ter.BuildGrid();
        var spawn = new Vec2(startRoom.Center.X + 0.3, startRoom.Center.Y);
        var baseXy = new Vec2(startRoom.Center.X - startRoom.Width / 2 + 0.3, startRoom.Center.Y - startRoom.Depth / 2 + 0.3);
        return new BunkerLevel
        {
            Seed = seed, Terrain = ter, Open = open, OpenN = n, OpenCell = g, Rooms = rooms,
            StartRoom = rooms.IndexOf(startRoom), Spawn = spawn, Base = baseXy, Puddles = puddles, Pits = pits,
            Labels = new[] { new LevelLabel("way in", new Vec3(baseXy.X, baseXy.Y, 1.4)) },
        };
    }

    /// <summary>
    /// Rebar pits (new, not in the reference): a 0.5-0.7 m deep hole of 0.9-1.5 m in a room other than the start, with
    /// bent reinforcing bars standing up from the bottom to about the floor and a few lying across. The cells over
    /// the hole are taken out of the open-space grid (the Thing walks round it, the cabinet is never put on it).
    /// </summary>
    private static List<Pit> DigPits(Terrain ter, bool[] open, int n, double g, List<Room> rooms, Room start, int count, int seed)
    {
        var pits = new List<Pit>();
        if (count <= 0) return pits;
        var rng = new Rng(seed * 7919 + 17);
        double res = ter.Resolution, o = ter.Origin;
        for (int tries = 0; pits.Count < count && tries < count * 30; tries++)
        {
            Room rm = rooms[(int)Math.Floor(rng.NextDouble() * rooms.Count)];
            if (rm == start || rm.Width < 2.2 || rm.Depth < 2.2) continue;
            double hx = 0.45 + rng.NextDouble() * 0.3, hy = 0.45 + rng.NextDouble() * 0.3, depth = 0.5 + rng.NextDouble() * 0.2;
            var c = new Vec2(rm.Center.X + (rng.NextDouble() - 0.5) * (rm.Width - 2 * hx - 0.8),
                             rm.Center.Y + (rng.NextDouble() - 0.5) * (rm.Depth - 2 * hy - 0.8));
            var pit = new Pit(c, hx, hy, depth);
            bool clash = false;
            foreach (Pit q in pits) clash |= q.Contains(c.X, c.Y, hx + hy + 0.5);
            if (clash) continue;
            for (int iy = 0; iy < ter.N; iy++)
                for (int ix = 0; ix < ter.N; ix++)
                {
                    double px = o + ix * res, py = o + iy * res;
                    if (!pit.Contains(px, py)) continue;
                    int k = ter.Index(ix, iy);
                    ter.Heights[k] = (float)-depth;
                    ter.Materials[k] = Levels.Materials.DarkRock;
                }
            int bars = 7 + (int)(rng.NextDouble() * 6);
            for (int b = 0; b < bars; b++)
            {
                double bx = c.X + (rng.NextDouble() - 0.5) * 2 * (hx - 0.05), by = c.Y + (rng.NextDouble() - 0.5) * 2 * (hy - 0.05);
                var axis = new Vec3((rng.NextDouble() - 0.5) * 0.7, (rng.NextDouble() - 0.5) * 0.7, 1).Normalized();
                double len = depth + 0.05 + rng.NextDouble() * 0.15;
                ter.AddCylinder(new Vec3(bx, by, -depth) + axis * (len / 2), axis, 0.006, len, Levels.Materials.RustySteel, "rebar");
            }
            for (int b = 0; b < 3; b++) // bars lying across, a little below the rim
            {
                bool alongX = rng.NextDouble() < 0.5;
                double z = -0.1 - rng.NextDouble() * 0.25, off = (rng.NextDouble() - 0.5) * 2 * ((alongX ? hy : hx) - 0.1);
                Vec3 at = alongX ? new Vec3(c.X, c.Y + off, z) : new Vec3(c.X + off, c.Y, z);
                ter.AddCylinder(at, alongX ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0), 0.006, 2 * (alongX ? hx : hy) + 0.2, Levels.Materials.RustySteel, "rebar");
            }
            for (int j = 0; j < n; j++)
                for (int i = 0; i < n; i++)
                    if (pit.Contains(o + (i + 0.5) * g, o + (j + 0.5) * g, g / 2)) open[j * n + i] = false;
            pits.Add(pit);
        }
        return pits;
    }

    /// <summary>Raises a bump of gravel/rock in the heightfield. Reference: <c>Terrain.stampRubble</c>.</summary>
    private static void StampRubble(Terrain ter, double cx, double cy, double r, double height, Rng rng)
    {
        int N = ter.N;
        double res = ter.Resolution, o = ter.Origin;
        float[] hf = ter.Heights;
        int iy0 = Math.Max(0, (int)Math.Floor((cy - r - o) / res)), iy1 = Math.Min(N - 1, (int)Math.Ceiling((cy + r - o) / res));
        int ix0 = Math.Max(0, (int)Math.Floor((cx - r - o) / res)), ix1 = Math.Min(N - 1, (int)Math.Ceiling((cx + r - o) / res));
        for (int iy = iy0; iy <= iy1; iy++)
            for (int ix = ix0; ix <= ix1; ix++)
            {
                double dx = o + ix * res - cx, dy = o + iy * res - cy, d = MathUtil.Hypot(dx, dy) / r;
                if (d >= 1) continue;
                int k = ter.Index(ix, iy);
                hf[k] = (float)Math.Max(hf[k], 0.01 + height * (1 - d * d) * (0.75 + 0.5 * rng.NextDouble()));
                ter.Materials[k] = (byte)(rng.NextDouble() < 0.5 ? Levels.Materials.Gravel : Levels.Materials.DarkRock);
            }
    }
}
