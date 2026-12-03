using System;
using System.IO;
using System.Linq;
using System.Text.Json;
using Saltopto.Sim.Numerics;

namespace Saltopto.Tests.Golden;

/// <summary>
/// Loads golden JSON written by tools/golden/export.js from the JS reference simulation.
/// Regenerate with <c>node tools/golden/export.js</c>; the files are committed so tests do not need Node.
/// </summary>
public static class GoldenData
{
    private static readonly Lazy<string> DataDir = new(FindDataDir);

    /// <summary>Parses tools/golden/data/<paramref name="name"/>.json. Dispose the result (use <c>using</c>).</summary>
    public static JsonDocument Load(string name)
    {
        string path = Path.Combine(DataDir.Value, name + ".json");
        if (!File.Exists(path))
            throw new FileNotFoundException($"Golden file '{name}.json' not found. Run: node tools/golden/export.js", path);
        return JsonDocument.Parse(File.ReadAllBytes(path));
    }

    public static double[] Doubles(this JsonElement e) => e.EnumerateArray().Select(x => x.GetDouble()).ToArray();

    public static Vec3 Vec3(this JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble());

    /// <summary>Reference quaternions are arrays [w, x, y, z].</summary>
    public static Quat Quat(this JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble(), e[3].GetDouble());

    public static double Num(this JsonElement e, string property) => e.GetProperty(property).GetDouble();

    private static string FindDataDir()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Saltopto.sln")))
                return Path.Combine(dir.FullName, "tools", "golden", "data");
        }
        throw new DirectoryNotFoundException("Repository root (Saltopto.sln) not found above " + AppContext.BaseDirectory);
    }
}
