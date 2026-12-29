# Why the car did not complete a lap: diagnosis and status

Evidence is offline only. No physical run was made after these changes.

## Recordings and tracks

| Recordings (20261228) | Content |
|---|---|
| 191732 | Track 1 (hand drawn), stationary camera |
| 222700, 222743, 222817, 224142 | Track 2 (printed), clockwise view, stationary |
| 224418, 230213 to 234435 | Track 2, counter-clockwise; every driving test |
| 221909, 230134 | Desk or hand, no track |

There is no driving on Track 1 and no right-turn driving data yet. In 230134 the old
code accepted a desk as track and sent throttle byte 132.

## Causes

1. Perception dropped a valid road: the near dash was judged by the image center
   instead of its lane, and clipped or foreshortened dashes and edges were rejected.
2. Each drop cuts the throttle and restarts a slow ramp, so the car crawled.
3. Furniture above the horizon was accepted as track (234435 frames 294, 295, 298).
4. Steering bytes 116-123 gave no measurable left turn over about 19 cm of travel.
   Only 96 and 160 were observed to steer. Weak partial steering is the first
   suspect, not a hardware defect; docs/MEASUREMENTS_HE.md separates the two.

Causes 2 and 4 are not changed yet.

## Perception fixes (no control change)

| Offline check | Before | After |
|---|---|---|
| 234435, frames measured / longest drop | 92.7% / 11 | 99.4% / 0 |
| 234014 | 86.0% / 12 | 98.7% / 0 |
| 233910 | 88.3% | 99.0% |
| 230306 | 47.7% | 92.3% (rest inferred) |
| Desk 230134 accepted as track | 7% | 0% |
| Accepted frames with points above the horizon, 234435 | 3 | 0 |
| Track 1 rendered lap, clockwise, usable | 59.5% | 87.7% |
| Same lap, center wrong by more than 3.5 cm | 56 of 220 frames | 0 |
| Track 2 rendered lap, clockwise, usable | 50.6% | 94.4% |
| Rendered car 11 cm off center (outside the lane) | 0% usable | 0% usable |

Rendered laps use the owner's track photos, not a real camera on the track. Drifting
out of a rendered lane, perception stops at 5.1 cm (Track 1, half lane 6.2 cm) and
6.6-7.2 cm (Track 2, 7.9 cm). Processing: median 17-20 ms, p95 up to 31 ms, serial.

Remaining: at about 15 cm/s the rendered Track 1 lap still has 4-6 short losses, the
longest 10 frames (about 6 cm), where the inner edge of a tight corner is not seen.

## Speed (Track 2, dash pitch 3.7 cm)

| Throttle byte | 137 | 140 | 143 | 144 |
|---|---|---|---|---|
| cm/s | 1.7 | 2.3 | 2.7 | 6.7 (two samples, not steady) |

Average of the long run: 2.1 cm/s. One lap in 60 s needs 5.5 cm/s on Track 1
(3.3 m) and 4.5 cm/s on Track 2 (2.7 m). The limit stays at 144.

## Assignment

"Guidelines", first bullet: "The actual track may change, yet the minimal requirement
in order to pass is to perform a full (single) loop on the given track in under 1
minute, without getting off the track(stay in the lane)." No direction is specified.
Whether a home-made track counts as "the given track" must be confirmed with the
lecturer.

## Next

1. Owner measures turning radius and speed (docs/MEASUREMENTS_HE.md).
2. Control: throttle recovery after a short loss, then steering calibration.
3. First supervised lap attempt on Track 1.
