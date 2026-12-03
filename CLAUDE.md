# CLAUDE.md — working rules for this repository

Saltopto (working title) is an open-source (GPLv3) horror game about remotely operating small, physically
simulated robots in dark, procedurally generated bunkers. The player never sees the place directly: only what
the robot measured (dToF point cloud, low-res camera photos, laser scans, telemetry).

Read these before changing anything:
- `docs/DESIGN.md` — what the game is, pillars, VS1 scope
- `docs/ARCHITECTURE.md` — layers, data flow, the rules that keep the code clean
- `docs/ROADMAP.md` — milestones; work on the current one only

## The maintainer
- Patrik is a mechatronics student; strong in physics, control and hardware, **new to C#, Godot, git and
  Linux**. Talk to him in **Czech**. Explain jargon and tools briefly when they first come up.
- Everything in the repository is in **English**: code, comments, UI strings, docs, commit messages.
- He playtests; you cannot. After a change that affects feel or visuals, say exactly what to try and what to
  look for.

## Hard rules
1. **Layer boundaries are enforced by project references** (see ARCHITECTURE.md). `Saltopto.Sim` never
   references Godot. `Saltopto.Base` (base station) never sees ground truth, only packets. Do not work around
   this with statics, reflection or "temporary" shortcuts.
2. **Determinism.** Fixed time step, all randomness from seeded `Rng` instances owned by the subsystem that
   uses them. No `System.Random`, no `DateTime.Now`, no `Dictionary` iteration order in simulation logic.
3. **SI units everywhere** (m, s, kg, rad, W, J). Suffix only when it is not SI (`angleDeg`, `ramMb`).
4. **No singletons and no global "the robot".** Everything that exists once now (robot, link, base station)
   may exist several times later (squad). Pass dependencies explicitly.
5. **The JavaScript reference (`reference/core.js`) is the source of truth for behaviour** until a module is
   ported and covered by golden tests. When porting, match it; when you want to change behaviour, do it in a
   separate, explained step after the port passes.
6. **Every simulation change comes with a test.** `dotnet test` must pass before you call something done.
7. **Small steps.** One milestone task at a time, a commit per working step, a short summary in Czech of what
   changed and why. Ask before large refactors or new dependencies.
8. Prefer data (resources, JSON, parameter records) over code branches for things that will vary: robot parts,
   materials, levels, tools.
9. Do not "fix" a failing golden test by loosening tolerances. Find out which side is wrong and report it.

## Commands
- Build and test the simulation: `dotnet test` (from the repository root)
- Regenerate golden data from the JS reference: `node tools/golden/export.js`
- Run the game: open `game/project.godot` in Godot (.NET edition), F5
- Headless Godot (CI / smoke test): `godot --headless --path game --quit-after 300`

## Layout
```
sim/        Saltopto.Sim       pure C#: math, rng, world, physics, robots, sensors, link (no Godot)
base/       Saltopto.Base      base station: mapping, scan matching, fusion, exploration (packets only)
game/       Godot project      rendering, UI, input, audio, PS1 look; thin layer over sim/ and base/
tests/      xUnit tests        unit, golden (vs JS reference), property and performance tests
reference/  JS simulation      the browser prototype this game is forked from (read-only)
tools/      scripts            golden data export and other helpers
assets-src/ asset sources  .blend files, raw audio (not imported by Godot; see docs/ASSETS.md)
docs/       design, architecture, roadmap, assets
```

## When unsure
Prefer the simplest thing that keeps the boundaries. Write down open questions in `docs/DECISIONS.md`
(date, question, options, what was chosen and why) instead of silently picking one.
