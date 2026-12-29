# Racing control and reproducible performance evaluation

> This page describes the predictive controller of the procedural simulator. The car was
> driven by `src/racecar/control/floor.py`; see ARCHITECTURE.md and CONTROL_SAFETY.md.

The objective is the shortest reliably contained lap, then the largest number of
valid laps in 60 seconds. A stopped vehicle is not a successful autonomous race.
Containment, stopping authority and fresh observations take priority over speed.

The calibrated controller fits a local path to current image-derived points. Pure
pursuit uses a speed-dependent lookahead shortened for tight upcoming curvature.
Its metric trajectory is a bicycle-model prediction, displayed separately from
observed center markings. No simulator position, route coordinates, speed or lap
truth enters this controller. Command history supports a dynamics-based speed
estimate; it is explicitly a model estimate, not measured physical velocity.

The predictive speed strategy limits velocity by lateral acceleration,
`v <= sqrt(a_lateral / abs(curvature))`. Backward propagation through the upcoming
path reserves braking travel before tighter corners. Visible road length additionally
requires `v * latency + v² / (2 * braking) <= visible_distance - margin`.
Confidence reduces the envelope. Acceleration is limited, while an urgent reduction
can immediately request neutral. Once reliable geometry opens up after a turn, the
target increases again. The image-space baseline remains available without metric
calibration; it cannot establish metric stopping distance.

Camera/transport/actuator delay, processing time, braking, response lag and steering
limits matter together. The current speed model and lateral-acceleration parameters
are synthetic engineering settings. Physical use requires measured conservative
braking and dynamics at the selected actuator limits, camera pose/lens calibration,
and supervised progressive tests. Proportional throttle is not a speed sensor;
battery voltage, surface friction, gyro behavior and tire slip can change response.

Compare the earlier confidence/curvature baseline against predictive speed control:

```powershell
.venv\Scripts\python.exe scripts\benchmark_simulation.py --layout all --style all --strategy both --max-throttle .65 --acceleration-rate 1.5
```

Reports retain configuration, code hashes, valid lap times, departures, automatic
stop episodes, average/maximum simulated speed, steering variation/rate, observation
states and camera/render-to-control computation percentiles. Camera and command
delays are separate configurable simulated delays. This computation metric is not
physical exposure-to-actuation or browser glass-to-glass latency. Zero human
interventions in simulation does not imply an unassisted physical race occurred.

Tune on multiple layouts/colors/seeds, retain a held-out set, and reject an apparent
speed improvement if containment or failure recovery deteriorates. Compare total
valid-lap success and worst cases before comparing times among successful runs.
After choosing a candidate, vary lighting, delay, camera pose, markings, folds and
perception failure. Full evidence and unresolved failures belong in the results;
do not publish only the fastest oval. Current cross-layout tuning is in progress.

Five isolated tests validate stopping-distance equations, anticipation of a tight
corner, confidence/latency effects, short visibility and invalid inputs. Control
tests also reject non-finite confidence and degenerate/out-of-frame paths. These
tests establish component behavior, not a fastest-safe physical operating envelope.
