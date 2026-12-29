# Amazing Race — autonomous FPV RC car

A Windows/Python program that drives a small proportional-steering RC car around a
hand-drawn track, using only the car's own camera. No human steers or sets the speed,
no map is used, and everything works without internet.

**The problem.** From a live FPV video, find the lane in real time and send wheel and
speed commands so that the car completes as many laps as possible in one minute
without leaving the lane. **Scope:** camera input, track detection, control, safety,
recording, simulation, a local web page and tests. Racing against other cars, reverse
driving and obstacles are out of scope.

## Result

Track 1, clockwise, 29 December 2026, one autonomous 60-second run:

| | |
|---|---|
| Laps from a standing start | **4 in 51.6 s** |
| Lap times (external phone video) | 13.0, 12.4, 13.0, 12.9 s |
| Lane | the car body touched no solid line in any checked frame; closest about 1 cm |
| Average speed (external video) | about 24 cm/s |
| Camera frames with the lane measured | 1496 of 1501 |

How it was measured, the failed runs before it and the simulated results are in
[RACE_RESULTS](docs/RACE_RESULTS.md).

## Known limits

- **Only Track 1, clockwise, was driven successfully.** Track 2 and counter-clockwise
  driving are not supported: Track 2 failed on the car and in simulation, and
  counter-clockwise fails in simulation.
- One run gave this result. Most earlier runs lost the track; it is not a reliability figure.
- Start on the dashed line at the beginning of the long straight. Starting inside a
  curve failed in simulation.
- The car's own speed estimate is about 20% below the speed in the external video,
  and its own lane margin is only a rough estimate.
- The control values fit this car. Another car needs its own checks and profile.
- The web page is responsive but was not opened on a real phone.

## Start (no car needed)

Windows, 64-bit Python 3.13. Install once ([details](docs/INSTALLATION.md)), then
double-click **run.cmd** and open http://127.0.0.1:8000. This mode cannot reach a car.

```bat
run.cmd doctor
run.cmd
run.cmd analyze --source "path\to\fpv-video.mp4"
run.cmd simulate --layout oval --style white --strategy both
.venv\Scripts\python.exe -m pytest -q
```

`analyze` writes the original video, the overlay and the CSV of a video into a new
folder under `recordings`.

## Drive the car

Only with a person beside the car and a hand near its switch. A new car first needs the
checks in the [hardware guide (Hebrew)](docs/FINALS_HE.md). The
[session guide (Hebrew)](docs/SESSION_HE.md) describes the rest:

```bat
scripts\race_session.cmd
scripts\race_fast.cmd
```

The first command checks neutral, STOP and steering with raised wheels, builds the
private profile and starts the runs. The second only repeats runs with that profile.
Each run needs `ARM REAL CAR` in the browser; STOP or Escape stops the car.

## What each run records

| File | Content |
|---|---|
| `original.mp4` | The camera video, unchanged |
| `overlay.mp4` | Lane center in yellow, lane lines, wheel and speed |
| `telemetry.csv` | `time,frame,wheel,speed`, one row per camera frame |

Wheel is 0-100 and 50 is straight ahead. Speed is the requested throttle, 0-100% of the
allowed limit, not the measured speed. Check a recording with
`run.cmd verify-recording recordings\SESSION`.

## How it works

1. **Camera:** 1280x720 H.264 at about 25 frames per second; only the newest frame is used.
2. **Track detection:** finds the dashes and both solid lines, places them on the floor
   and checks that they form a possible lane. No neural network.
3. **Control:** predicts where the car will be after the delay, picks a line it can
   really drive, and holds a target speed that is lower in turns.
4. **Safety:** a separate process sends the commands. Old frames, expired commands, a
   lost track or STOP lead to neutral, and driving never resumes by itself.

## Documents

[SRS](docs/SRS.md) · [Architecture](docs/ARCHITECTURE.md) ·
[Requirements audit](docs/REQUIREMENTS_AUDIT.md) · [Results](docs/RACE_RESULTS.md) ·
[Diagnosis of the failures](docs/DIAGNOSIS.md) · [Safety](docs/CONTROL_SAFETY.md) ·
[Simulator review](docs/SIMULATION_REVIEW.md) · [Tuning and benchmarks](docs/TUNING_AND_BENCHMARKS.md) ·
[Testing](docs/TESTING.md) · [Recording](docs/RECORDING.md) ·
[Demonstration](docs/DEMONSTRATION.md) · [Defence guide (Hebrew)](docs/DEFENSE_HE.md) ·
[AI disclosure](AI_USAGE.md)

Recordings, videos, course files, track photos and car profiles are private and are not
in this repository.
