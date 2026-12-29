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
4. The car drives straight at byte 117-118, not 128, so 116-123 is almost straight
   and 128 drifts right. Three independent estimates from the recordings agree.
5. The controller treated a sideways offset or a diagonal straight as a curve.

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

## Tight corners, control and delay

- Floor motion is measured from the camera (`perception/motion.py`) and carries the
  last seen road along; fresh dashes on it are accepted when a corner hides the rest.
- `control/floor.py` steers on the floor plane and learns the steering center.
- Short loss: the car follows the last road with up to 50% less throttle. It stops
  after 0.8 s or 14 cm, whichever is first; 8 cm if the motion was not measured. The
  distance includes the travel until the stop takes effect. Reason: half a Track 1
  lane is 6.2 cm; measured motion drifts about a tenth of the distance (1.4 cm), an
  unmeasured path in the tightest corner about 2.7 cm after 8 cm.
- Delay, recordings 2338-2344: a changed throttle byte becomes visible after
  0.23-0.30 s; with processing about 0.28 s in total. That is 6 cm at 22 cm/s and
  8 cm at 30 cm/s, so the controller predicts the position by 0.28 s. Resolution and
  cropping are unchanged.
- The CSV logged neutral for frames that arrived just before a decision. Fixed.

## Simulated laps, Track 1 photo, clockwise

`scripts/simulate_photo_track.py`; delay 0.28 s, straight request -0.33. This is a
simulation from a photo, not a physical result.

| Case | 7 cm/s | 15 | 22 | 30 |
|---|---|---|---|---|
| One lap | 46.5 s | 21.2 s | 14.2 s | 10.5 s |
| Smallest distance of the car center to an edge | 4.6 cm | 4.5 cm | 4.1 cm | 2.8 cm |
| Weak left steering (0.026/cm) | not run | lap | lap | **lost at 0.41** |
| Weaker right steering (0.045/cm) | not run | lap | lap | lap |
| 5% of frames lost | not run | lap | lap | lap |
| Delay 0.40 s instead of 0.28 s | not run | lap | **left the lane, 0.18** | **left the lane, 0.14** |
| Four laps | not run | not run | 57.3 s | 41.8 s |

Failures: **Track 2 is not solved**: every run at every speed stops safely at 0.40-0.43
of the lap, because its hairpin leaves the camera view. Track 1 counter-clockwise also
stops, at 0.17-0.19. At 30 cm/s the wheels come close to the line. The old controller
finished no lap; it stopped at 0.06-0.29.

## Speed

Track 2 recordings, corrected for the delay (the earlier table was not):

| Throttle byte | 137 | 140 | 142 | 143 | 144 |
|---|---|---|---|---|---|
| cm/s | 1.0 | 2.1 | 2.8 | 4.7 | 3.8 (three samples) |

The motion is uneven, with peaks of 8-11 cm/s, and byte 144 was never held steadily.

| Target | Track 1 (3.3 m) | Track 2 (2.7 m) |
|---|---|---|
| One lap in 60 s, passing grade | 5.5 cm/s | 4.5 cm/s |
| **Four laps in 60 s, the target** | **22 cm/s** | **18 cm/s** |

Byte 144 is probably far too slow for four laps. The starter protocol allows 0-255 with
128 as stop and gives no reason for 144; it was this project's own bench limit. The
owner approved single steps up to 160 for `floor_measure` only. Driving stays at 144.

## Next

The owner's session: docs/SESSION_HE.md. Requirement status: docs/REQUIREMENTS_AUDIT.md.
