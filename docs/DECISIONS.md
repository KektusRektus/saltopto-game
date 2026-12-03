# Decisions

| Date | Question | Decision | Why |
|------|----------|----------|-----|
| 2026-12-03 | Engine | Godot 4 (.NET edition), C# | Free and open source; text-based scenes suit AI-assisted work; C# fast enough for the 20 kHz physics and sensor raycasts. Cost: no web export for now (the JS prototype stays as the public browser demo). |
| 2026-12-03 | License | GPLv3 for code | Forks must stay open. Assets: CC BY-SA 4.0 unless noted. |
| 2026-12-03 | Simulation vs. engine physics | Own deterministic simulation in pure C#; Godot only renders | Hopper needs a stiff spring at 20 kHz; determinism for tests and replays; base station must be provably blind to truth. |
| 2026-12-03 | What the player sees | Sensors only; reality only from the operator's first-person view (intro, review) | Pillar 1, and it is what makes it scary. |
| 2026-12-03 | Monster in VS1 | Yes (the Thing, simple) | Horror is the core; test early whether it works. |
| 2026-12-03 | Weapons | Yes, as payload components with mass, power and recoil; only the strobe in VS1 | The player is not powerless, but every tool costs grams and watts. |
| 2026-12-03 | Engine and .NET versions | Godot 4.7.2 (.NET), `net8.0` for every project, `global.json` allows newer SDKs | 4.7.2 is the newest stable `Godot.NET.Sdk`; .NET 8 is the LTS that Godot 4.x targets. Bump both together, in their own commit. |
| 2026-12-03 | Solutions | Root `Saltopto.sln` (all projects, used by `dotnet test` and CI) plus `game/Saltopto.Game.sln` (what the Godot editor looks for: `<assembly_name>.sln` in the project folder) | Keeps the Godot editor's Build button working without custom settings. Both must list the same game dependencies. |
| 2026-12-03 | Layer checks | Project references plus `tests/Architecture/LayerBoundaryTests.cs` (Sim/Protocol/Base never reference Godot; Base never references Sim) | A forbidden reference fails `dotnet test`, not just a code review. Banning `System.Random`/`DateTime.Now` with an analyzer is open (would be a new dependency; decide in M1). |
| 2026-12-03 | Math types | `Vec3`, `Quat` (w, x, y, z), `Mat3` (row-major) as immutable `readonly record struct`s in `Saltopto.Sim.Numerics`; operations written term for term like core.js | Bit-identical results to the reference for everything that is plain arithmetic (golden test `math_seed2024`). Value types: no allocations in the 20 kHz loop. |
| 2026-12-03 | libm differences (sin, cos, atan2, exp... differ from V8 by 1-2 ulp, and between Windows and Linux) | Keep `System.Math`; do not port V8's fdlibm. Golden tests use the tolerances from ARCHITECTURE.md; exact where only arithmetic and the RNG are involved. | It is a game, faithful to physics, not bit-faithful to a JS engine: 1e-16 relative error is far below any physical or sensor noise. Replays stay deterministic on one platform. Revisit only if a golden test fails for this reason and cannot be explained otherwise. |
