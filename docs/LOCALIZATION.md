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

Run (8 seeds per mission, about 10 s):
```powershell
$env:SALTOPTO_BENCH=8; dotnet test tests -c Release --filter LocalizationBenchmark --logger "console;verbosity=detailed"
```
Without `SALTOPTO_BENCH` the test runs two seeds as a smoke test.

## Results (median over 8 seeds of each run's value)

| step | mission | max xy cm | final xy cm | max abs z cm | max yaw deg | map p90 cm | worst z cm |
|---|---|---|---|---|---|---|---|
| reference matcher (M5) | out-and-back | 10.9 | 4.9 | 16.5 | 1.30 | 11.2 | 20.0 |
| reference matcher (M5) | room-laps | 10.1 | 9.1 | 5.4 | 2.09 | 8.0 | 24.3 |
| reference matcher (M5) | no-scan | 8.6 | 3.4 | 5.4 | 0.42 | 10.2 | 9.5 |

The worst runs lose the floor: the height estimate jumps by 20 cm or more in one bad landing, outside the reach of
the registration (30 cm search, 12 cm step limit), and the map is built on the wrong height from then on
(map p90 16 cm).
