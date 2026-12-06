# Architecture

## Layers (C# projects; references only point downwards)
```
game/ (Godot, C#)          rendering, terminal UI, input, audio, PS1 shaders, intro and review scenes
   │  uses
   ▼
Saltopto.Base              base station: packet decoding, mapper, scan matcher, camera/laser fusion,
   │  uses (packets only)   explorer, hop prediction. Sees ONLY what arrived over the link.
   ▼
Saltopto.Sim.Protocol      packet types shared by robot firmware and base station (plain data)
   ▲
   │  uses
Saltopto.Sim               world, terrain/level generation, physics, robots, components, firmware,
                           link model, the Thing. Knows the truth. No Godot types.

Saltopto.Numerics          pure math used by all three above (vectors, quaternions, matrices, JS-compatible
                           helpers, seeded RNG). No world, no truth; references nothing.
```
- `Saltopto.Base` must not reference `Saltopto.Sim`, only `Saltopto.Sim.Protocol` (and `Saltopto.Numerics`). The compiler then makes it
  impossible for map building to cheat with ground truth. Debug/review views that compare map vs. truth live
  in `game/` (or a separate `Saltopto.Debug` project) which may reference both.
- Robot **firmware** (estimator, controller, mission logic) lives in `Saltopto.Sim` but only gets sensor
  readings and commands through an explicit `FirmwareIO` object, never the `Robot` truth state.

## Simulation core
- `World` owns terrain, robots, things, link, clock and RNG streams. `World.Step()` advances one physics tick.
- Physics tick: 50 µs (20 kHz) as in the reference, run as substeps inside Godot's `_PhysicsProcess`.
  Budget: one robot < 2 ms per 60 Hz frame. Measure in a benchmark test from M2 on.
- Robots are **a body plus components**:
  - `ILocomotor` — produces forces/torques on the body (VS1: `HopperLeg`, `PropRing`)
  - `ISensor` — samples the world at its own rate, emits readings to firmware (`ToF8x8`, `Esp32Cam`,
    `LaserLine`, `Imu`)
  - `IPayload` — tools and weapons (VS1: `Strobe`)
  - `PowerSystem` — battery and every consumer's draw
  - `Radio` — talks to the `Link`
  Components declare mass, inertia contribution, power draw and mounting pose; the robot sums them.
- Future multibody physics (parts editor): the seam is `ILocomotor` + body. Keep the hopper's specialised
  integrator inside `HopperLeg`; do not spread hopper assumptions into `World` or the base station.
- Terrain queries go through one interface (`ray`, `solidAt`, `topAt`, materials). Godot's physics is **not**
  used for the simulation; Godot only draws. (Possible later: an `ITerrain` backed by Godot/Jolt colliders.)

## Link and base station (M5)
- `RadioLink` (in `Saltopto.Sim`, fitted with `World.FitRadio`) carries packets one at a time; `Delivered` hands
  each received packet to whoever listens, `CorrectionSource` asks for the correction to send back down.
  `World` knows nothing about `Saltopto.Base`: the game (or a test) wires `link.Delivered = station.Receive` and
  `link.CorrectionSource = () => station.Correction`.
- `BaseStation` (in `Saltopto.Base`): received dToF frame → corrected with the current scan-matching transform →
  batch of 6 → registered to the map (`Matcher`) → per-frame floor height → loop closure check (rebuilds the map)
  or insert into `Mapper` → keyframes. Features are switches in `BaseStationParams` (tech tree).
- Anything drawn from the map comes from snapshots the base station prepares at batch times, never from the
  renderer calling the map's filters (they keep caches that scan matching reads; see DECISIONS.md).

## Determinism and RNG
- `Rng` = mulberry32, identical to the reference (golden test `rng_mulberry32_12345`).
- One stream per subsystem, derived from the level seed and a fixed subsystem id. Adding a new consumer must
  not change any other stream.
- Same seed + same inputs ⇒ same run. Inputs are recorded per tick ⇒ replays and the after-mission review.

## Testing
- **Golden tests**: `tools/golden/export.js` runs the JS reference and writes JSON (hop trajectories, a ToF
  frame, level generation, radio link, base station map and scan matching). C# tests compare. Tolerances: RNG exact; level generation exact; ToF frame within
  1e-9 m; camera stills: pixels, thumbnail and tile labels exact, exposure and tile features within 1e-12
  relative (a texture hash takes sin of large arguments, where .NET and V8 differ in the last bit); hop trajectories within 1e-6 m for the first 0.5 s (chaos makes later divergence expected — then
  compare statistics: mean apex height, mean hop length, energy ±1 %).
- **Property tests**: energy conservation without damping, no NaNs, quaternion norms, frame-rate independence.
- **Performance tests**: ticks per second for one and four robots; fail if below budget.
- CI (GitHub Actions): `dotnet test` and a headless Godot smoke run on every push.

## Porting order (see ROADMAP)
math & rng → terrain + level gen → robot physics → sensors → firmware (estimator, controller) → link →
base station (mapper, matcher, fusion, explorer, hop prediction) → the Thing.
Port faithfully first, then improve in separate commits.

## Game layer (Godot)
- Scenes: `Intro` (first person, operator), `Terminal` (the game), `Review`.
- The terminal renders into a low-resolution viewport for the PS1 look; the operator scene shows the same
  viewport on the in-world monitor, which is how the "sit down and go fullscreen" transition works.
- Godot nodes read from the simulation and send commands; they never change simulation state directly.
