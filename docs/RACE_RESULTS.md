# Race results and conclusions

## Observed physical evidence

The owner's camera report verified H.264, 1280x720, 1491 frames, approximately
24.997 source-PTS FPS and zero interruptions. Its old configured 60-second timeout
ended that diagnostic. The owner later verified neutral, steering, throttle, STOP and
link-loss stopping up to byte 144. Driving tests on Track 2 on 28 December ended in
track loss after part of a lap. Three attempts on Track 1 on 29 December drove about
98, 130 and 113 cm and lost the track in a right-hand end turn. No physical lap or external race video is claimed.

## Simulated laps on the real Track 1 photo

With the steering and slowdown measured on 29 December, a clockwise lap at throttle 144
takes about 45 s, but only with a right steering limit of 184 or more. Four laps in 60 s
appear only at throttle 160 and with a smaller slowdown in turns than recorded. Track 2
stops at about 0.4 lap. Conditions and failures: DIAGNOSIS.md. These are not physical
results.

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

## Conclusion and next gate

The implemented architecture supports offline camera-only analysis, autonomous
control, isolated actuation, recording and a mobile UI. The fastest demonstrated
synthetic laps are encouraging, while tight/decorated turns and actual physical
performance remain acceptance blockers. At the finals, verify basic hardware and
stopping first, then run short contained trials and progressively increase the
verified speed envelope. Record all failures, interventions and actual lap times
from the external video. Do not replace missing physical results with these numbers.
