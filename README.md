# Amazing Race — autonomous FPV RC car

**Result: 4 laps in 51.6 seconds**, fully autonomous, inside the lane.
Track 1, clockwise, from a standing start. Laps: 13.0, 12.4, 13.0, 12.9 s.

**[Watch the video](demo/four_laps_combined.mp4)** (external view and the car's camera, same run,
real speed; [direct download](https://github.com/jonathanj2601/I2SE-Ex4/raw/main/demo/four_laps_combined.mp4), 38 MB)
· [Telemetry CSV](demo/telemetry.csv) · [How it was measured](docs/RACE_RESULTS.md)

## Problem and scope

From the live camera video of a small RC car, find the lane in real time and send wheel
and speed commands, so that the car completes as many laps as possible in one minute
without leaving the lane and without a human driver. The project covers track detection,
control, safety, recording, simulation, a local web page and tests.

## How it works

1. **Camera:** only the newest frame is used, at about 25 frames per second.
2. **Track detection:** finds the dashed line and both solid lines and places them on the floor.
3. **Control:** predicts where the car will be after the delay, picks a line it can really
   drive, and slows down for turns.
4. **Safety:** a separate process sends the commands. An old frame, a lost track or STOP
   means neutral, and the car never continues by itself after a fault.

## Run it without a car

Windows, 64-bit Python 3.13. [Install once](docs/INSTALLATION.md), then:

```bat
run.cmd
run.cmd analyze --source "path\to\fpv-video.mp4"
run.cmd simulate --layout oval --style white --strategy both
.venv\Scripts\python.exe -m pytest -q
```

`run.cmd` serves the web page at http://127.0.0.1:8000. `analyze` writes the original video,
an overlay with the lane center, wheel and speed, and a CSV file.

## Drive the car

`scripts\race_session.cmd` guides through the checks and the runs; see the
[session guide](docs/SESSION_HE.md) and the [hardware checks](docs/FINALS_HE.md) (Hebrew).
Keep a hand near the car's switch.

In the CSV (`time,frame,wheel,speed`), wheel 50 is straight ahead and speed is the
requested throttle in percent, not the measured speed.

## Known limits

- Only Track 1, clockwise, works. Track 2 and counter-clockwise driving are not supported.
- The result comes from one run; earlier runs failed ([list](docs/RACE_RESULTS.md)).
- Start on the dashed line at the beginning of the long straight.
- The web page was not tested on a real phone.

## Documents

[SRS](docs/SRS.md) · [Requirements](docs/REQUIREMENTS_AUDIT.md) · [Architecture](docs/ARCHITECTURE.md) ·
[Simulation review](docs/SIMULATION_REVIEW.md) · [Tuning and benchmarks](docs/TUNING_AND_BENCHMARKS.md) ·
[Testing](docs/TESTING.md) · [Results](docs/RACE_RESULTS.md) · [Diagnosis](docs/DIAGNOSIS.md) ·
[Safety](docs/CONTROL_SAFETY.md)
