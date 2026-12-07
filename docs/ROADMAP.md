# Roadmap to VS1

Each milestone ends with: tests green, a short demo Patrik can run, a commit tagged `m<N>`.

| # | Milestone | Done when |
|---|-----------|-----------|
| M0 | **Setup** | Repo on GitHub, GPLv3 `LICENSE`, solution with `sim/`, `base/`, `sim/Protocol`, `tests/`, empty Godot .NET project in `game/`, CI running `dotnet test` and headless Godot. |
| M1 | **Math, RNG, golden harness** | Vector/quaternion helpers, `Rng` matches `rng_mulberry32_12345` exactly, golden JSON loader in tests. |
| M2 | **Terrain + bunker generator** | Port of `Terrain` and `genBunker`; `level_bunker_*` golden tests exact; Godot draws the level (debug view). |
| M3 | **Hopper physics** | `Robot` body, `HopperLeg`, `PropRing`, battery; `hop_*` golden tests; benchmark ≥ 20 kHz with margin. Godot shows the robot hopping under keyboard control (debug "truth" camera). |
| M4 | **Sensors + firmware** | `Imu`, `ToF8x8` (golden `tof_bunker_seed7`), Mahony estimator, hop controller, assists (lean, point-and-click). |
| M5 | **Link + base station map** ✓ | Radio model, packets, `Saltopto.Base` mapper and scan matcher; terminal shows the live point cloud from packets only. Done 2026-12-03 (tag `m5`): radio with relays, fading and store-and-forward; dToF packets; Mapper (carving, triangulation, refinement, fine mode), Matcher (ICP, floor height, loop closure), BaseStation with correction downlink; debug view draws the map from packets (B). |
| M6 | **Camera, laser, terminal UI** ✓ | `Esp32Cam` stills with PS1 look, laser sweep, photo strip, telemetry panels, hop preview. Done 2026-12-06: camera (bit-exact), Cassette Terminal UI with gamified operator settings, laser line sweep, relays, debug panel. Hop preview moved after VS1. |
| M7 | **Horror + objective** ✓ | The Thing, strobe payload, objective, battery/link/destruction failure states, after-mission review. Done 2026-12-06: Thing (placeholder model), strobe, cabinet laser scan + mapped floor objectives, battery and contact failures, review; loop closure by operator scan spins at known places. |
| M8 | **Operator intro + VS1 build** (Patrik 2026-12-06: VS1 counts as done without M8; intro and sound later, no Windows build needed) | First-person intro (throw, walk, sit, screen goes fullscreen), sound pass, Windows build for friends, playtest notes. |

## Core (after VS1, in progress)
- [x] Main menu: Play with difficulty (Things count, speed, cooldown), debris and bunker size, site seed
- [x] Intro cutscene (placeholder art, AnimationPlayer, sound cues) → terminal; Esc back to the menu
- [x] Second unit: the walker (quadruped) from the menu, with dToF, camera, 8 relays, strobe and one Kalman filter (IMU, leg odometry, SLAM); maps the cabinet with its dToF
- [ ] Editor (announced in the menu)
- [ ] Sounds for the cues (docs/ASSETS.md), models for the placeholders (docs/TWEAKING.md)

## After VS1 (not now)
Hop preview · Thing models (Patrik) at `game/models/thing.tscn` · Manual map-fix tools for the operator (drag or rotate a misplaced stretch of the map, pin a known spot; feeds the pose graph as a prior) · more enemy types · more tools and weapons · more objective types · multi-floor bunkers (layers) · acoustic
propagation (delay, echo, reverb to the robot's microphone and to the operator) · first-person-quality animations ·
squad of 4 and relays as a gameplay system · microphone and sound-based Thing ·
more level types (bando, sewer, mine) · tech tree progression (radio, battery, props, sensors, base-station software; DESIGN.md) · parts editor and new
locomotion (needs the multibody decision recorded in DECISIONS.md first).
