# Race results and conclusions

## Physical result: 4 laps in 51.6 seconds

[Video](../demo/four_laps_combined.mp4) · [telemetry](../demo/telemetry.csv).
Recording `20261229_200012_60d361fc`, Track 1 (hand-drawn, 160 x 60 cm), clockwise,
29 December 2026. One autonomous 60-second run, throttle limit byte 152, target speed
26 cm/s on straights and 18 cm/s in turns. The run ended at its time limit, not by a fault.

| Measurement | Source | Value |
|---|---|---|
| Lap times, line to line | external phone video | 13.0, 12.4, 13.0, 12.9 s |
| Four laps from a standing start | external phone video | 51.6 s |
| Lap times | car's own camera, independent | 12.8, 13.0, 12.8, 12.7 s |
| Average speed over the four laps | external phone video | about 24 cm/s |
| Typical speed on the long straight | external phone video | about 36 cm/s |
| Closest distance of the car body to a solid line, four laps | external phone video | about 1 cm |
| ... in the unfinished fifth lap | external phone video | about 0.8 cm |
| Running frames with the lane measured / inferred / predicted | telemetry | 1496 / 1 / 4 of 1501 |
| Processing per frame | telemetry | median 23 ms, 95% below 28 ms |
| Frame received to decision made | telemetry | median 27 ms, 95% below 45 ms |
| Original, overlay and CSV | `verify-recording` | valid, 1580 frames each |

The distance to the lines was measured in every second frame of the phone video: the
picture was aligned to the empty track and the outline of the car compared with both
lines. The car did not touch or cross one in any of them. Expect an error of a few
millimeters, because the phone was held by hand and the car has height.

The car's own estimates are less exact. Its speed was about 20% too low (19 cm/s on
average), and its lane margin showed -1.2 cm at one moment at which the phone video shows
the car inside the lane. The external video decides.

## Earlier physical runs, 29 December 2026

Distances are the car's own estimate.

| Run | Track | Throttle limit | Result |
|---|---|---|---|
| 033342, 033618, 033744 | 1 | 144 | lost the track in an end turn after 107, 140 and 123 cm |
| 173648, 174357 | 1 | 144 | lost the track after 95 and 87 cm |
| 180320 | 1 | 144 | **full 60 s without a loss, 2 laps of about 25 s** |
| 182946 | 1 | 152 | lost the track at the first right turn |
| 183317 | 2 | 152 | lost the track at the start |
| 185433 | 1 | 152 | growing steering swing, then a false stop in a turn |
| 200012 | 1 | 152 | **4 laps in 51.6 s** |

Test drives on 28 December, partly on Track 2, completed no lap. The causes and fixes are in
[DIAGNOSIS.md](DIAGNOSIS.md).

## Simulated laps on the real Track 1 photo

With the final code, four simulated laps finished in 6 of 6 runs, at an assumed delay of
0.28 s and of 0.33 s, in 68-70 s with at least 1.1 cm to the lines. The real car was
faster than this simulation, so its lap times are a rough guide only. With the same code
Track 2 stops at 0.48 lap and Track 1 counter-clockwise at 0.18-0.20. Older simulated cases: DIAGNOSIS.md.

## Synthetic comparison

Eighteen 60-second cases compared baseline and predictive control at the same 0.65
throttle ceiling and 1.5/s acceleration request limit, across three layouts and
three appearances. Original reports retain parameters/code hashes and all failures.

| Layout/appearance | Baseline valid laps | Predictive valid laps | First baseline/predictive lap |
|---|---:|---:|---|
| Oval white | 2 | 3 | 29.8 / 18.8 s |
| Oval pink | 1 | 3 | 30.6 / 19.2 s |
| Oval dark | 0 | 0 | Neither finished |
| Hairpin white/pink/dark | 0 each | 0 each | Stopped before completion |
| Serpentine white/pink/dark | 0 each | 0 each | Stopped before completion |

After improving fresh boundary support and replacing on/off speed corrections with
an inverse-response acceleration request, a new pink-oval trial completed four valid
laps: 14.70, 14.85, 14.25 and 13.95 seconds, zero departures, mean speed 0.396 m/s,
maximum 0.471 m/s and no automatic stop episodes. This follow-up has not established
the same improvement across every layout. A later white-hairpin case advanced about
5.64 m of a 9.61 m loop and stopped. Safe stops are failures to finish, not successes.

Computation latency varied with host load; the pink follow-up measured about 45 ms
median and 68 ms p95 including synthetic camera rendering. These are virtual-time
race trials, not verified physical real-time deadlines or exposure-to-actuation
latency. The camera/command model each adds 50 ms separately. Latest-frame ingestion
and independent command expiry protect operation when computation falls behind.

Sensitivity tests with a different synthetic steering/wheelbase also remain
simulated evidence; changing unmeasured dynamics must never be presented as real
calibration or as proof the original failed scenarios passed.

## Conclusion

The goal of the assignment, one lap in under a minute inside the lane, was reached with
four laps in 51.6 s. What made it possible was mostly measuring the real car: its delay,
its steering response and the full steering range. Classical image processing was enough
for this track, and it explains every stop.

What is not solved: Track 2, counter-clockwise driving, starting inside a curve and
proof of repeatability, since the four-lap result comes from a single run.
