# Amazing Race — autonomous FPV RC car

**Result: 4 laps in 51.6 seconds**, fully autonomous, inside the lane.
Track 1, clockwise, from a standing start. Laps: 13.0, 12.4, 13.0, 12.9 s.

**[Download the video](https://github.com/jonathanj2601/I2SE-Ex4/raw/main/demo/four_laps_combined.mp4)**
(MP4, 38 MB): external view and the car's camera, same run, real speed.
Also: [telemetry CSV](demo/telemetry.csv) · [how it was measured](docs/RACE_RESULTS.md)

**Contents:** [Problem, goal and scope](#problem-goal-and-scope) · [Architecture](#architecture) ·
[How it works](#how-it-works) · [Folder structure](#folder-structure) · [Install](#install) ·
[Run](#run) · [Drive the real car](#drive-the-real-car) · [Tests](#tests) · [Results](#results) ·
[Known limits](#known-limits) · [Documents](#documents)

## Problem, goal and scope

**Problem.** A small RC car carries a forward camera and is controlled over WiFi. The track is
drawn on a flat canvas (160 x 60 cm): two solid lines with a dashed line in the middle. The
video arrives late, the lines often leave the view in turns, and the car has no speed sensor.

**Goal.** Drive as many laps as possible in one minute, using only the live camera video,
without leaving the lane and without a human driver.

**In scope**

- Real-time detection of the lane and its middle line.
- Automatic steering and speed control, with independent safety stops.
- A recording of every run: original video, overlay video and a CSV file.
- A simulator, analysis of recorded video, a local web page and automatic tests.

**Out of scope:** a map of the track, a trained neural network, obstacles and other cars, and
any cloud service. After installation everything runs offline.

## Architecture

```mermaid
flowchart TB
  Car["Car camera (RTSP)"] --> Acq
  File["Recorded video"] --> Acq
  Sim["Simulator camera"] --> Per
  Acq["acquisition<br/>newest frame"] --> Per["perception<br/>lane on the floor"]
  Per --> Con["control<br/>steering and speed"]
  Con -->|"short-lived command"| Saf["hardware<br/>separate safety process"]
  Saf -->|UDP| Motors["Car motors"]
  Con -->|"simulated command"| Sim
  Acq --> Rec["recording<br/>video, overlay, CSV"]
  Con --> Rec
  Per --> Web["web<br/>local page"]
  Web -->|STOP| Saf
```

All modules are in `src/racecar`:

| Module | What it does |
|---|---|
| `acquisition` | Reads the camera or a video file. While driving, only the newest frame is used, so old frames never pile up. |
| `perception` | Finds the dashed line and the two solid lines, places them on the floor in centimeters and measures the car's own motion. Also draws the overlay. |
| `control` | Turns the lane into steering and throttle. `floor.py` drove the real car; `predictive.py` drives the built-in simulator. |
| `hardware` | Safety process, UDP commands, car profile checks and the guided physical session. |
| `recording` | Writes the original video, the overlay and the CSV in the background, and verifies that their frames match. |
| `simulation` | Procedural tracks, a simulated camera and a car model with delays. |
| `calibration` | Optional camera lens calibration. It was not used in the four-lap run. |
| `web` | Local page: choose a mode, watch the video, start, STOP and open recordings. |
| `runtime.py`, `physical.py` | Connect the modules for the web page and for a camera run. |
| `run_report.py`, `phone.py` | Analyze a run after it ended, from the car's recording or from a fixed phone video. |

More detail: [Architecture](docs/ARCHITECTURE.md).

## How it works

### Track detection

1. The frame is reduced to 640 pixels wide, and markings that stand out from the road are
   extracted. Dark lines on a light road and light lines on a dark road are both supported.
2. Short marks that form a smooth chain become the dashed middle line. The long lines on its
   two sides become the lane borders.
3. The camera's height and angle are fixed, so each point is converted to a place on the
   floor. Distances there show whether a line really is about half a lane from the dashes.
4. Consecutive floor images are compared to measure how far the car moved and turned. This is
   its only speed sensor.
5. Every result has a confidence score. If the evidence is too weak, the lane is reported as
   not found instead of being guessed.

### Steering

- A command affects the picture only about 0.28 s later. The controller first predicts where
  the car will be at that moment, from its measured motion and the commands already sent.
- It compares curves that the car can really drive and prefers those that keep the car body
  away from both solid lines. On straights it aims at a point ahead, so the wheels stay calm.
- It keeps correcting its steering model (straight-ahead position and turning strength) from
  the car's own motion.

### Speed control

- The target in the four-lap run was 26 cm/s on straights and 18 cm/s in turns. The car slows
  down before a turn that it sees.
- The throttle is adjusted from the measured speed and never passes the limit in the car's
  approved profile.
- While the lane is visible, the throttle stays high enough to keep the car rolling. Without
  reliable track evidence the car stops (see Safety).

### Safety

- A separate process sends the commands, so it can stop the car even if the video or the web
  page is stuck.
- A command expires after 0.15 s. A frame older than 0.20 s, a communication error, STOP or
  the end of the run sends neutral.
- If the lane disappears for a moment, the car may follow the last road it saw, for at most
  0.8 s and 14 cm (8 cm if its motion cannot be measured). Then it stops.
- After a fault the car never continues by itself. A person must clear the fault and arm again.
- The normal start opens no camera and cannot move a car. Driving needs a verified car profile
  and a typed confirmation.

More detail: [Control and safety](docs/CONTROL_SAFETY.md).

## Folder structure

```text
I2SE-Ex4/
├── demo/               video and telemetry of the four-lap run
├── docs/               SRS, architecture, tests, results and guides
├── configs/            default settings, templates and an example profile
├── scripts/            command-line tools and Windows shortcuts (.cmd)
├── src/racecar/        the application, see the module table above
├── tests/              automatic tests
├── run.py              entry point on every system
├── run.cmd             the same entry point for Windows
├── requirements.in     direct dependencies
├── requirements-dev.in the same plus the test tools
└── requirements.lock   exact versions and hashes for Windows
```

Runs create `recordings/` and `reports/` locally. Both are ignored by Git.

## Install

### What was tested

| System | Simulation, recorded video, web page, tests | Real car |
|---|---|---|
| Windows 11, Python 3.13 | Tested | **Tested only here** |
| Linux: Ubuntu 24.04 in WSL, x86-64, Python 3.12 | Tested | Not tested |
| macOS | **Not tested**; ready-made packages exist for macOS 15 or newer | Not tested |

You need Git, internet access for the installation, and 64-bit
[Python 3.13](https://www.python.org/downloads/). No car is needed.

### Windows

In CMD:

```bat
git clone https://github.com/jonathanj2601/I2SE-Ex4.git
cd I2SE-Ex4
py -3.13 -m venv .venv
.venv\Scripts\python.exe -m pip install --require-hashes -r requirements.lock
.venv\Scripts\python.exe run.py doctor
```

Installing without internet is described in the [installation guide](docs/INSTALLATION.md).

### macOS and Linux

In a terminal:

```bash
git clone https://github.com/jonathanj2601/I2SE-Ex4.git
cd I2SE-Ex4
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-dev.in
.venv/bin/python run.py doctor
```

- `requirements.lock` holds Windows packages only, so it is not used here.
- On Ubuntu, if `venv` is missing: `sudo apt install python3-venv`.
- If `python3 --version` is older than 3.12, use `python3.13` instead of `python3`.

On every system `doctor` should print `"dependencies_available": true`.

## Run

The commands are the same on every system; only the path of Python differs. On Windows,
`run.cmd` is a shortcut for `.venv\Scripts\python.exe run.py` (in PowerShell: `.\run.cmd`).

### Web page

| Windows | macOS and Linux |
|---|---|
| `.venv\Scripts\python.exe run.py` | `.venv/bin/python run.py` |

Open http://127.0.0.1:8000, keep **Closed-loop simulation** and press **Start simulation**.
The page shows the camera view, the detected lane, the steering and the speed. With recording
on, the run is saved in `recordings/`. Press Ctrl+C in the terminal to close the program.

### Simulation from the command line

| Windows | macOS and Linux |
|---|---|
| `.venv\Scripts\python.exe run.py simulate --layout oval --style white --strategy both --duration 20` | `.venv/bin/python run.py simulate --layout oval --style white --strategy both --duration 20` |

This compares the two controllers for 20 simulated seconds each. Pictures and `results.json`
are saved in `reports/simulation/`. A lap needs a longer run: without `--duration` it is 60
simulated seconds each, which takes a few minutes.

### Recorded video

**In the web page, without any file of your own:** first record a simulation as above. Then
reload the page, choose **Recorded video analysis**, select its `original.nut` and start.

**From the command line,** with an H.264 or H.265 video from the car's own camera. Such videos
are private and are not in this repository, and the combined demo video is not suitable,
because it shows two views side by side. Replace `my_video.mp4` with your file, and `SESSION`
with a folder name from `recordings/`:

| Windows | macOS and Linux |
|---|---|
| `.venv\Scripts\python.exe run.py analyze --source my_video.mp4` | `.venv/bin/python run.py analyze --source my_video.mp4` |
| `.venv\Scripts\python.exe run.py verify-recording recordings\SESSION` | `.venv/bin/python run.py verify-recording recordings/SESSION` |

`analyze` creates a new folder in `recordings/` with the original video, `overlay.mp4` (lane
center in yellow, wheel and speed) and `telemetry.csv`. `verify-recording` checks that the
frames of all three match.

The CSV columns are `time,frame,wheel,speed`. Wheel 50 is straight ahead. Speed is the
requested throttle in percent, not the measured speed.

## Drive the real car

Real driving was tested **only on Windows 11**, with one car. Its values, such as the
steering center and the delay, do not fit another car without new measurements.

1. Connect the computer to the car's WiFi and keep a hand near the car's switch.
2. Run `scripts\race_session.cmd`. It guides through the checks with raised wheels, the
   measurements and the runs, and asks for a typed confirmation before every movement.
3. Put the car on the dashed line at the beginning of the long straight.

Read the [session guide](docs/SESSION_HE.md) and the [hardware checks](docs/FINALS_HE.md)
first (both in Hebrew).

## Tests

| Windows | macOS and Linux |
|---|---|
| `.venv\Scripts\python.exe -m pytest -q` | `.venv/bin/python -m pytest -q` |

| System | Passed | Skipped |
|---|---:|---:|
| Windows 11 | 303 | 3 |
| Ubuntu 24.04 (WSL) | 302 | 4 |

Three skipped tests need a private track recording; the fourth on Linux checks the Windows
launcher. The tests never connect to a car. Some of them run in real time, so close heavy
programs first. The suite was run in parts on both systems.

What is covered and how: [Testing strategy](docs/TESTING.md).

## Results

| Measurement of the four-lap run | Value |
|---|---|
| Four laps from a standing start | 51.6 s |
| Lap times | 13.0, 12.4, 13.0, 12.9 s |
| Average speed; typical speed on the long straight | about 24 cm/s; about 36 cm/s |
| Closest distance of the car body to a solid line | about 1 cm |
| Frames in which the lane was measured directly | 1496 of 1501 |
| Processing time per frame | median 23 ms, 95% below 28 ms |

Times, speeds and distances come from the external phone video, frames and processing time
from the car's telemetry. The car did not touch a solid line in any checked frame (every
second one). Earlier runs failed; all of them are listed in the
[race results](docs/RACE_RESULTS.md), and their causes are in the [diagnosis](docs/DIAGNOSIS.md).

## Known limits

- Only Track 1, clockwise, works. Track 2 and counter-clockwise driving are not supported.
- The four laps come from one run, so repeatability is not proven.
- The car must start on the long straight; starting inside a turn is not supported.
- The car's own speed estimate was about 20% too low; the external video is more exact.
- In the built-in simulator only the oval track was completed. The hairpin and serpentine
  tracks stop before the end of a lap.
- The web page adapts to a small screen but was not tested on a real phone.
- macOS was not tested.

## Documents

| Document | Content |
|---|---|
| [SRS](docs/SRS.md) | Software requirements |
| [Requirements checklist](docs/REQUIREMENTS_AUDIT.md) | Each assignment requirement and its status |
| [Traceability](docs/TRACEABILITY.md) | What is proven on the real car and what is still open |
| [Architecture](docs/ARCHITECTURE.md) | Data flow, timing and safety states |
| [Control and safety](docs/CONTROL_SAFETY.md) | Controller and stopping rules |
| [Simulation review](docs/SIMULATION_REVIEW.md) | Comparison of simulators and the chosen one |
| [Tuning and benchmarks](docs/TUNING_AND_BENCHMARKS.md) | How parameters were chosen and compared |
| [Testing strategy](docs/TESTING.md) | Test levels and evidence |
| [Race results](docs/RACE_RESULTS.md) | All physical and simulated results |
| [Diagnosis](docs/DIAGNOSIS.md) | Failures, causes and fixes |
| [Installation](docs/INSTALLATION.md) | Offline installation on Windows |
| [Acknowledgments](ACKNOWLEDGMENTS.md), [third-party notices](THIRD_PARTY_NOTICES.md) | Sources and libraries used |
