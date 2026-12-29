# Testing and evidence

Latest full suite, 29 December 2026: 303 passed, 3 skipped, six unittest subtests passed.
The three skipped tests need a private recording of the car standing on a straight; with
such a recording from 28 December they pass too. They do not fit recordings of a drive.

The suite was run in parts. Three real-time camera and web tests failed once while other
parts loaded the computer; their files then passed three times out of three alone, so
close other programs first. One upstream Starlette/httpx deprecation warning remains.
Tests never connect to the physical car: real UDP transports are replaced by fake sockets
or journal actuators.

The levels of evidence are kept apart: unit tests, replay of real recordings, closed-loop
simulation, and the physical run measured from the external video (RACE_RESULTS.md).
Passing software tests is never reported as a physical result.

Coverage includes source authorization before av.open; real synthetic H.264/HEVC
encoding and decoding; variable PTS; continuous/timed camera stop; Windows CMD launch
without PowerShell; MJPEG delivery; three contrast appearances and illumination;
expired/unknown/adjacent/transverse perception cases; metric width and missing-edge
inference; controller direction and invalid values; curvature/braking/visibility
speed planning; independent stale-command/frame and producer-death stopping;
whole-footprint simulation, delays and action-dependent images; native-resolution
recording, exact minimal CSV, bitstream payload identity, source failure, disk/queue
failure and nonblocking recording controls; web capabilities, authentication and
physical-fault latching using only local synthetic video.

A slow-controller integration test verifies that source video, overlay and CSV keep
the native number of frames while control intentionally skips stale images. A HEVC
controlled-stop test verifies reordered decoder frames are drained into recording.
Source frame IDs and held evidence are explicit; source and decision times differ.

```bat
.venv\Scripts\python.exe -m pytest -q
run.cmd doctor
.venv\Scripts\python.exe scripts\install_offline.py
run.cmd verify-recording recordings\SESSION_ID
```

Private full-video evaluation processed all eight track FPV sources and the no-track
negative. The known 1505-frame negative was fully rejected after the latest evidence
gates. This is development coverage, not independent labeled accuracy. External
videos are evaluated as external demonstrations rather than navigation benchmarks.

Browser testing exercised simulation, countdown, live MJPEG, finalization/history and
representative phone sizing. The phone layout keeps Start/Stop accessible while
viewing camera output. The page was never opened on a real phone. A fresh clone with the
offline wheels was installed on the development computer and ran `doctor`, `simulate`,
`analyze` and the web page; another computer was not tried. Read FINALS_HE.md before any
physical operation.
