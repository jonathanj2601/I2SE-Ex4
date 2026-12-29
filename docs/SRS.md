# Software Requirements Specification

Status: requirements of 27 December 2026. A requirement below is not a claim of
completion; the evidence is in REQUIREMENTS_AUDIT.md and TRACEABILITY.md. FR04 is not met:
only Track 1, clockwise, was driven successfully.

| ID | Requirement | Acceptance evidence |
|---|---|---|
| FR01 | Real-time autonomous FPV control | Physical camera-to-command demonstration with measured latency |
| FR02 | At least one full valid lap in under 60 seconds | Timed physical run without boundary crossing or human steering/throttle |
| FR03 | Maximize valid laps within a 60-second race | Lap count, times, off-track events and all failures in the race report |
| FR04 | Generalize to changing track layouts | Held-out layouts; no route-specific navigation input |
| FR05 | Overlay centerline, wheel and speed | Timestamped annotated video and live view with defined units |
| FR06 | Support replay, simulation, physical preview and physical racing | End-to-end tests for each mode with common perception/controller |
| FR07 | Respond to commands in closed-loop simulation | Opposite commands change subsequent state and camera images |
| FR08 | Resemble the real FPV camera and controls | Camera/dynamics calibration and documented fidelity limits |
| FR09 | Provide a simple smartphone web application | iPhone Safari operates a local UI over a verified offline connection |
| FR10 | Record original video, overlay and required CSV | Frame counts, PTS correspondence and no unexplained time drift |
| FR11 | Define training/tuning and benchmarks on simulation and real footage | Session-level data splits, baselines, metrics and reproducible configurations |
| FR12 | Demonstrate and record actual physical races in class | Original evidence and a documented physical demonstration |
| FR13 | Provide README, SRS, simulation review, tests and conclusions | Reviewed documentation linked to implementation and evidence |
| FR14 | Adapt to white/pink surfaces with dark markings and dark surfaces with light markings | Representative perception and closed-loop cases in each style |
| FR15 | Infer road membership geometrically even when inside/outside share color | Handmade-surface tests with identical road/background colors |
| FR16 | Reject adjacent segments, decorations and unrelated markings | Negative/ambiguous cases; no unjustified branch switching |
| FR17 | Distinguish measured, inferred, predicted and unknown observations | Machine-readable states and matching semantic visualization |
| SR01 | Default physical operation to DISARMED | Startup and transition tests with mock actuators |
| SR02 | Require deliberate physical arming and expire commands | Invalid/stale command rejection independent of capture/UI |
| SR03 | Stop on stale frames, worker/communication failures and shutdown | Failure-injection tests and later physical stop measurements |
| SR04 | Never resume after a fault/reconnection automatically | Latched-fault state-machine tests |
| SR05 | Preview must not initialize a motor sender | Import/construction tests and absence of actuator dependencies in preview |
| SR06 | State communication-loss limitations honestly | Elevated-wheel firmware watchdog verification before floor motion |
| NFR01 | Operate offline on Windows with the installed project Python | Restart, disconnected-network and offline dependency-install tests |
| NFR02 | Avoid accumulating stale camera frames | Latest-frame policy and queue-age metrics |
| NFR03 | Keep recording/web work off the control critical path | Slow-client/slow-writer tests with measured control deadlines |
| NFR04 | Reserve simulator ground truth for evaluation | Controller input contracts expose images and timestamps only |
| NFR05 | Keep all private references and credentials out of Git | check-ignore, tracked-file and proposed-commit review |
| NFR06 | Use understandable modules, tests, AI disclosure and attribution | Architecture review, test results and usage/attribution logs |

The allowed driving area is the road between outer boundaries, including the dashed
centerline. Conservative evaluation uses the whole vehicle footprint. Exact judging
rules, track dimensions and race direction still require on-site confirmation.
Manufacturer live-stream claims (720p/20 FPS/HEVC) and app-recording claims
(1080p/25 FPS/H.264) must be verified separately. No reverse driving is required.

Initial engineering targets, subject to measurement: perception/control p95 below
25 ms at working resolution, fresh-frame control at nominal 20 FPS, and explicit
abstention on unreliable images. These are not assignment thresholds or achieved results.
