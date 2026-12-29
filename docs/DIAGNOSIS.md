# Why the car did not complete a lap: diagnosis and status

The newest physical evidence is the three Track 1 attempts of 29 December 2026. The
changes made after them were tested offline only.

## Recordings and tracks

| Recordings (20261228) | Content |
|---|---|
| 191732 | Track 1 (hand drawn), stationary camera |
| 222700, 222743, 222817, 224142 | Track 2 (printed), clockwise view, stationary |
| 224418, 230213 to 234435 | Track 2, counter-clockwise; every driving test |
| 221909, 230134 | Desk or hand, no track |

The three attempts of 20261229 below are the first driving on Track 1. In 230134 the old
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
  8 cm at 30 cm/s. The controller predicts by 0.36 s, which includes turning the wheels. Resolution and
  cropping are unchanged.
- The CSV logged neutral for frames that arrived just before a decision. Fixed.

## Physical attempts, Track 1, clockwise, 20261229

033342, 033618 and 033744 all lost the track in a right-hand end turn. Measured from
their recordings (floor motion and transmitted bytes; the external video was not
available for this analysis):

| Finding | Measured |
|---|---|
| Straight, throttle 144 | 11-14 cm/s |
| Wheel at 160 before the loss, run 1 | from 9.2 s to 16 s; perception valid until 15.8 s |
| Right radius at 160 | mean 30 cm; 23-34 cm in half-second windows |
| End-turn centerline from the track photo | about 22 and 19 cm on average, 8-15 cm locally |
| Curvature per steering byte | 0.00084/cm, zero at 119-120 |
| Speed in tight turns, throttle 144 | 3-7 cm/s, also in the left curve at byte 96 |
| Processing per frame | median 33-36 ms; 14-18 ms in the rehearsal, so the laptop was loaded |

The same line predicts a 16 cm radius near byte 193; that is an extrapolation. The
controller had assumed twice the real steering effect, so it reached 160 late. On the
same recordings the new controller asks for 160 earlier by 2.4, 2.8 and 0.7 s.

## Simulation with the measured car

`scripts/simulate_photo_track.py` now applies bytes, the measured steering and the
slowdown in turns. Speed tighter than a 23 cm radius and above byte 144 is assumed. The
margin is from the outline of the car (3.5 x 8 cm, from photos) to the nearest line.
Throttle 144, three random seeds each:

| Case | Result | Smallest margin |
|---|---|---|
| Old controller, bytes 96-160 | lost in the end turn at 0.39 lap, 3 of 3 (as on the car) | - |
| New line only, 96-160 | lost in the same turn at 0.42 lap, 3 of 3 | - |
| Wider steering only, 72-192 | lap, 3 of 3, 45-46 s | 2.5 cm |
| Both | lap, 3 of 3, about 45 s | 2.9 cm |

The wider steering makes the lap possible; the new controller adds tolerance. In single
runs the old one lost the track with a 12% weaker steering and at throttle 160, and the
new one finished both. Right limit with the new controller, two seeds each: 168 and 176
lost, 184 lap with 1.9 cm, 192 and 208 lap with 2.8 cm. In the gentle left curve the car
stays within 1.1 cm of the dashes. Started in the left curve, the old controller also
loses the second end turn, as in 033744.

Still failing: Track 2 stops at 0.43 lap, and Track 1 counter-clockwise at 0.24, there
with the car on the line (not repeated with the speed control below).

## Speed control and time for four laps

The controller holds a target speed measured from the floor picture: 18 cm/s in curves at
limit 144, rising to 25.5 at 192, and 13 cm/s more on a straight. It slows down when a
curve comes into view and until 25 cm of straight road have passed after it. The
throttle correction learned in turns is kept apart from the one for straights.

How turns slow the car above byte 144 is unknown. The two columns are the two simple
possibilities that both fit the recordings at 144. One simulated lap each, times four;
steering 88-192, delay 0.28 s, one seed:

| Throttle limit | Turns cost a fixed speed | Turns cost a share of the speed |
|---|---|---|
| 144 | 179 s | 179 s |
| 148 | 97 s | 128 s |
| 152 | 75 s | 105 s |
| 156 | 68 s | 92 s |
| 160 | 65 s | 84 s |
| 168 | 62 s | 72 s |
| 176 | **58 s** | 67 s |
| 184 | **55 s** | 62 s |
| 192 | **52 s** | **57 s** |

The smallest margin in these laps was 1.9 cm. (144 and 148 were run with an earlier speed
table; the throttle limit, not the target, decides there.)

Main risk: the change from the left curve into the second end turn. With 26 cm/s in
curves one of four runs lost the track there at the measured delay. With 23 cm/s both
runs passed, also at 0.32 s, but the same start failed at 0.36 s. Four laps pass this
place four times.

## Earlier simulation, before the steering was measured

It assumed a car that turns about twice as tightly and does not slow down in turns.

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
owner approved steps up to 192 in the v2 profile, one step after each clean lap.

## Next

The owner's session: docs/SESSION_HE.md. Requirement status: docs/REQUIREMENTS_AUDIT.md.
