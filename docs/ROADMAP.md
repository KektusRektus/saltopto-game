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
| M6 | **Camera, laser, terminal UI** | `Esp32Cam` stills with PS1 look, laser sweep, photo strip, telemetry panels, hop preview. |
| M7 | **Horror + objective** | The Thing, strobe payload, objective, battery/link/destruction failure states, after-mission review. |
| M8 | **Operator intro + VS1 build** | First-person intro (throw, walk, sit, screen goes fullscreen), sound pass, Windows build for friends, playtest notes. |

## After VS1 (not now)
Manual map-fix tools for the operator (drag or rotate a misplaced stretch of the map, pin a known spot; feeds the pose graph as a prior) · more enemy types · more tools and weapons · more objective types · multi-floor bunkers (layers) · acoustic
propagation (delay, echo, reverb to the robot's microphone and to the operator) · first-person-quality animations ·
squad of 4 and relays as a gameplay system · microphone and sound-based Thing ·
more level types (bando, sewer, mine) · tech tree progression (radio, battery, props, sensors, base-station software; DESIGN.md) · parts editor and new
locomotion (needs the multibody decision recorded in DECISIONS.md first).
