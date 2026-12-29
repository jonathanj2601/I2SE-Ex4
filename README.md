# Amazing Race — autonomous FPV RC car

An offline Windows/Python system for driving a proportional-steering RC car from
its camera frames. The objective is the most valid laps in 60 seconds, with at
least one contained physical lap under a minute. Driving over the dashed centerline
is allowed; the entire car must remain between the outer road boundaries.

## Start

From this checkout, double-click **run.cmd**, or run it in CMD. Open
http://127.0.0.1:8000. Default startup supports simulation and local video analysis;
it cannot connect to a car or initialize a motor sender.

```bat
run.cmd doctor
run.cmd
run.cmd analyze --source "path\to\local-video.mp4"
run.cmd simulate --layout all --style all --strategy both
run.cmd verify-recording recordings\SESSION_ID
```

[Installation and offline restore](docs/INSTALLATION.md) ·
[Physical session guide in Hebrew](docs/SESSION_HE.md) ·
[Hardware checks in Hebrew](docs/FINALS_HE.md) ·
[Requirement-by-requirement audit](docs/REQUIREMENTS_AUDIT.md)

## Implemented

- One explicitly authorized camera connection, H.264/HEVC decoding and source timing.
- Continuous MJPEG preview; latest-frame control without an accumulating image queue.
- Adaptive contrast/geometry perception for white, pink and dark tracks, temporal
  acquisition, semantic diagnostics and explicit measured/inferred/unknown states.
- Predictive steering, image-space fallback, calibrated pure pursuit, curvature/
  visibility/braking speed planning and bounded acceleration.
- Procedural closed-loop FPV simulation with configurable camera, steering/vehicle
  response and delays. Simulator truth is reserved for evaluation.
- Separate actuator supervisor process, deliberate arming, stale-data/command expiry,
  latched faults, emergency stop and verified-profile gating.
- Original encoded video, annotated video and native-frame-rate four-column CSV;
  nonblocking recording controls, session IDs, manifests and local downloads.
- Responsive local web application, synchronization screen, offline assets, replay,
  simulation and separately enabled camera/racing modes.
- Offline calibration tools and bounded, explicitly authorized secured-wheel probes.

## Evidence and limits

The owner verified a real camera stream: H.264, 1280x720, approximately 25 FPS and
zero interruptions in a 60-second test. Manufacturer HEVC/20 FPS and app-recording
1080p claims are separate; the software does not force them onto the live stream.

A complete 18-case synthetic comparison improved first white/pink oval laps from
29.8/30.6 seconds to 18.8/19.2 seconds, with three valid laps and no departures in
those predictive cases. Other layouts/appearances still stopped before a lap.
These are simulated results, not proof of physical racing or universal robustness.
A complete 1505-frame known no-track clip was rejected; this is not a general
false-positive guarantee. Tests and current evidence are in PROJECT_STATUS.md.

The owner verified neutral, steering bytes 96/160, throttle, STOP and link-loss
stopping up to throttle byte 144. Three autonomous attempts on Track 1 on 29 December
2026 failed in a right-hand end turn; no physical lap was completed yet. Track 1 laps
are simulated only and Track 2 still fails in simulation ([diagnosis](docs/DIAGNOSIS.md)).
Actual iPhone reachability remains unverified. A physical lap is a mandatory
remaining acceptance gate. Never mark private verification flags true without
performing the tests. The image-space baseline can be tested after basic hardware
checks; metric racing additionally requires measured camera/dynamics calibration.

## Engineering and submission

[SRS](docs/SRS.md) · [Architecture and diagrams](docs/ARCHITECTURE.md) ·
[Simulator review](docs/SIMULATION_REVIEW.md) · [Racing control](docs/RACING.md) ·
[Testing](docs/TESTING.md) · [Recording](docs/RECORDING.md) ·
[Tuning and benchmarks](docs/TUNING_AND_BENCHMARKS.md) ·
[Demonstration](docs/DEMONSTRATION.md) · [Results](docs/RACE_RESULTS.md) ·
[AI disclosure](AI_USAGE.md)

The required demonstration includes both original car FPV and an external iPhone
video of actual autonomous driving. Keep original/overlay/CSV, external footage and
synchronization evidence together. Private references, photos, recordings, wheels,
credentials and local profiles are excluded from Git. No forms are submitted by
this project. The owner submits the repository link and required demonstration.

Integrated camera startup: see [the Hebrew retest guide](docs/CAMERA_RETEST_HE.md).
