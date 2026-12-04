# Localization

How the base station and the robot know where the robot is, and how well. Design goal (DESIGN.md pillar 5, Patrik
2026-12-04): the dToF (and later other sensors) is the primary source of the pose; IMU dead reckoning only gives a
rough prior. The reference's matcher (`Saltopto.Base.Mapping.Matcher`, golden-tested) is the baseline; every
improvement is a separate, measured step.

## Benchmark
`tests/Localization`: scripted missions in bunker 7 with the whole chain (robot, dToF, radio, base station,
correction downlink). After each step the robot stands for 1.5 s and its corrected estimate is compared with the
truth. Missions:
- **out-and-back**: scan spin, a short turn right and back to the start, then out through the north corridor into
  the next room and back (Patrik's report).
- **room-laps**: scan spin, two laps of the start room.
- **out-and-back-scans**: Patrik's path with a scan spin at every stop (what a careful operator does).
- **no-scan**: out into the corridor and back without a scan first.

Each variant (the reference matcher, then each improvement switched on) runs every mission. Run (32 seeds per
mission, about 2.5 min):
```powershell
$env:SALTOPTO_BENCH=32; dotnet test tests -c Release --filter LocalizationBenchmark --logger "console;verbosity=detailed"
```
Without `SALTOPTO_BENCH` the test runs two seeds as a smoke test.

## Results (median over 32 seeds of each run's value; worst z is the worst run)

Each variant includes the ones above it.

| variant | mission | max xy cm | final xy cm | max abs z cm | max yaw deg | map p90 cm | worst z cm |
|---|---|---|---|---|---|---|---|
| reference matcher | out-and-back | 11.1 | 5.3 | 9.8 | 1.06 | 11.2 | 33.5 |
| reference matcher | room-laps | 7.8 | 6.4 | 11.1 | 1.43 | 8.8 | 49.9 |
| reference matcher | out-and-back-scans | 10.5 | 3.4 | 11.5 | 1.75 | 11.0 | 47.0 |
| reference matcher | no-scan | 7.3 | 4.3 | 5.9 | 0.41 | 9.6 | 25.7 |
| + stance floor | out-and-back | 9.3 | 4.4 | 8.2 | 1.04 | 9.4 | 17.4 |
| + stance floor | room-laps | 8.7 | 6.9 | 6.0 | 1.32 | 6.6 | 10.7 |
| + stance floor | out-and-back-scans | 11.0 | 3.0 | 7.8 | 1.48 | 9.4 | 18.6 |
| + stance floor | no-scan | 6.4 | 3.1 | 4.5 | 0.39 | 9.4 | 7.7 |
| + spin scan | out-and-back | 11.9 | 5.6 | 7.3 | 0.95 | 10.0 | 11.8 |
| + spin scan | room-laps | 8.9 | 6.3 | 4.4 | 1.61 | 6.8 | 13.0 |
| + spin scan | out-and-back-scans | 10.6 | **0.4** | 7.9 | 1.74 | 10.0 | 16.0 |
| + spin scan | no-scan | 7.3 | 3.5 | 4.7 | 0.49 | 9.8 | 9.2 |
| + pose graph | out-and-back | 11.9 | 5.6 | 7.3 | 0.95 | 10.0 | 11.8 |
| + pose graph | room-laps | 8.9 | 6.3 | 4.4 | 1.61 | 6.8 | 13.0 |
| + pose graph | out-and-back-scans | 10.6 | 0.3 | 7.9 | 1.58 | **9.4** | 16.0 |
| + pose graph | no-scan | 7.3 | 3.5 | 4.7 | 0.49 | 9.8 | 9.2 |

Differences of 1-2 cm between variants on missions they do not touch are noise (the medians of 16 and 32 seeds
differ by that much) (every change shifts the radio
timing and with it every run).

The reference matcher's worst runs lose the floor: the height estimate jumps by 20 cm or more in one bad landing,
outside the reach of the registration (30 cm search, 12 cm step limit), and the map is built on the wrong height from
then on. (The first baseline, measured on 8 seeds before the robot sent its foot, was similar: the extra 13 bytes per
stance frame change the radio timing, so every run differs a little.)

## Steps

### 1. Stance floor (2026-12-04)
While standing, the robot's foot rests on the floor. The robot sends where it thinks its foot is (relative to its own
position estimate); the base station looks up the floor the map shows around that foot (the densest height band of
occupied cells within 25 cm, up to 40 cm above or below) and moves the batch and the correction by the median gap.
A wall does not fool it (its cells spread over all heights), and since a revisited floor was mapped earlier at the
right height, a 25 cm jump is pulled back in one batch (`tests/Localization/StanceFloorTests.cs`). Switch:
`BaseStationParams.StanceFloor`. Effect: the height no longer gets lost (worst 8-12 cm instead of 26-50 cm), the map
is cleaner (p90 down 1-3 cm); xy is unchanged, which is the next step's job (scan-to-map submaps).

Left over: the floor estimate sits about 0.5 cm low on average; heights still wobble by up to ~6 cm in flight between
stances. Fixed later (with step 2): next to a crate the densest band was the crate's top 34 cm up, and the fix
lifted the robot onto it; a band's count is now weighted by a Gaussian (12 cm) of its distance from the estimate.

### 2. Spin scans and anchors (2026-12-04)
Where the xy error comes from (measured per step): standing still, a batch of frames sees one direction only (8x8
zones, 45 degrees); the smallest information of x, y and yaw is about 0-1 against a threshold of 20, so the
registration cannot move the pose along the wall it sees, and the error collected in flight stays. Registering a
whole stance as one scan does not help (still one direction: it slid 12-17 cm along corridors, so that was dropped).

A spin in place is different: a full turn sees the room. The base station holds the frames of a spin back (shown as
an orange preview), registers them as one rigid 360 degree scan in full, and only then inserts them. Registered to
the map, this still failed on the way back: a drifting robot redraws the map where it hops (misplaced rays carve the
old walls and draw new ones), so the map follows its error. Hence **anchors** (Patrik's "overlapping scans snap
together"): a separate map of trusted spins only, never overwritten. The first spin is the first anchor; a later spin
registers to the anchors (or, where it does not overlap them, to the map), and if its information is at least 100 in
every direction it corrects the pose and becomes an anchor itself. A spin in a corridor (information 3-17: nothing
pins the corridor's axis) is inserted as usual and corrects nothing.
Switch: `BaseStationParams.SpinScan` (with `SpinScanMinTurn` 300 degrees, `SpinScanMinInformation` 100).

Effect: back at a scanned place, a spin brings the error from 2-18 cm to under 1 cm (final xy 0.3 cm on
out-and-back-scans). It does not help where no anchor reaches (the corridor and the next room: max xy stays about
12 cm) or without spins. Also tried and dropped: registering ordinary batches to the anchors first (end error better
in room-laps, but no gain in max xy and one height loss of 22 cm).

### 3. Pose graph (2026-12-04)
`Saltopto.Base.Mapping.PoseGraph`: robot poses (x, y, z, yaw) as nodes, measurements as edges, solved by
Gauss-Newton with preconditioned conjugate gradients (deterministic order). Every recorded batch is a node; the
edge to the previous node is the relative pose as placed (odometry plus the sequential scan matching), with a
standard deviation of 4 mm plus 3 % of the distance hopped (yaw: 0.1 degree, 0.5 degree per metre, 1 % of the angle
turned). The first node is fixed (the robot starts where it was placed). A spin registered to the anchors adds a prior
(1 cm, 0.3 degree) on its node, and its edge is set back to the pose before the spin began: the jump the anchors
made is new evidence, which the solve spreads back along the path since the last anchor, and the map is rebuilt
from the moved frames. A loop closure becomes an edge between the old keyframe's node and the current one instead
of the reference's spreading along the path. Other sensors can later add their own edges. Switch:
`BaseStationParams.PoseGraph`.

Effect: only where anchors are, which in the benchmark is the start room: on out-and-back-scans the map p90 goes
from 10.0 to 9.4 cm and the yaw error from 1.74 to 1.58 degrees; other missions have nothing to anchor and are
unchanged. In a test where the drift grows over 6 s between two spins, the frames in the middle of the drift end
up within 3 cm (`SpinScanTests`). Spreading is a guess at where the drift happened (evenly by the odometry
uncertainty), so single runs can get worse in places.

Two details found on the way: the edge must hold the pose from *before* the spin (not after its per-batch
registrations), or the graph agrees with the jump and moves nothing; and skipping per-batch registration during a
spin made the map better (p90 8.6 cm) but the robot's pose worse (max xy 14 cm), so it stays on.

Cost: solving is quick, rebuilding the map from every frame takes about 0.3 ms per frame (0.3 s for 1000 frames, a
minute of driving): the game stalls that long after an anchored spin, like after the reference's loop closures.
Open: rebuild in the background or only the chunks that moved.

Where the xy error is still left: in places no anchor reaches (corridors: nothing pins the corridor axis; the next
room until it has a trusted spin), max xy stays about 10-12 cm. Ideas for later: a wider sensor or a second one
(DESIGN: mixed sensor suites), spins at corridor ends, landing-foot constraints in the graph (the foot does not slide
while standing), and lower odometry drift.
