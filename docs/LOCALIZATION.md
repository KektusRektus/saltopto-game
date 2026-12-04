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
- **no-scan**: out into the corridor and back without a scan first.

Each variant (the reference matcher, then each improvement switched on) runs every mission. Run (16 seeds per
mission, about 30 s):
```powershell
$env:SALTOPTO_BENCH=16; dotnet test tests -c Release --filter LocalizationBenchmark --logger "console;verbosity=detailed"
```
Without `SALTOPTO_BENCH` the test runs two seeds as a smoke test.

## Results (median over 16 seeds of each run's value; worst z is the worst run)

| variant | mission | max xy cm | final xy cm | max abs z cm | max yaw deg | map p90 cm | worst z cm |
|---|---|---|---|---|---|---|---|
| reference matcher | out-and-back | 11.8 | 5.6 | 15.0 | 1.10 | 12.2 | 33.5 |
| reference matcher | room-laps | 10.4 | 8.6 | 11.3 | 1.67 | 9.2 | 49.9 |
| reference matcher | no-scan | 7.7 | 4.3 | 8.6 | 0.55 | 9.6 | 25.7 |
| + stance floor | out-and-back | 11.8 | 3.5 | 6.8 | 1.06 | 10.0 | 11.6 |
| + stance floor | room-laps | 8.7 | 7.3 | 6.0 | 1.28 | 6.6 | 10.7 |
| + stance floor | no-scan | 7.3 | 3.1 | 3.9 | 0.39 | 9.4 | 7.7 |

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
stances.
