# Testing and evidence

Latest full suite: 112 passed, six unittest subtests passed; one non-failing upstream
Starlette/httpx TestClient deprecation warning. Reports are kept privately under
reports/tests/. Tests never connect to the physical car. Real UDP transports are
replaced by fake sockets or journal actuators during automated tests.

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
viewing camera output. Actual iPhone Safari/USB connectivity, physical live remux,
glass-to-glass latency, clean reboot/restore, controls, watchdog and real laps still
require supervised verification. Read FINALS_HE.md before any physical operation.
