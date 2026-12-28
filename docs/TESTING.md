# Validation strategy and evidence

Tests must establish behavior, not merely successful execution. Private reference
videos/photos remain outside public fixtures. Public tests use original synthetic
inputs and parameterized track styles. Hardware tests are explicit opt-in only.

## Foundation

The dependency-free suite exercises normalized-command validation, non-finite input
rejection, exclusive expiry, future commands, neutral requests and source timestamps.
The environment doctor reports actual interpreter and installed distributions.
Initial result: all six dependency-free tests passed on the project Python 3.13.5.
`git check-ignore -v` confirmed exclusion of the assignment, investigation report,
virtual environment, wheelhouse, private profile, credentials and race recording
paths. No private files are tracked; no files have been staged.

## Planned component validation

Acquisition implementation now passes actual synthetic H.264/HEVC decoding and
variable-PTS preservation tests. The environment/video subset has 11 passing tests;
the complete current working tree has 16 passing tests (plus six unittest subtests).
The additional five tests cover the separate camera-diagnostic milestone: network
opt-in, worker output/rotation, corrupt input, CLI isolation and local preview HTTP.
All eleven private references were decoded end to end. This measures local decoding,
not vision accuracy, live latency or physical driving. Reports stay under reports/.

- Acquisition: frame counts/PTS, codecs, stream timeouts and latest-frame behavior.
- Perception: manually labeled visible center/boundary geometry, polarity, pink/white
  identical inside/outside surfaces, tight curves, adjacent sections and occlusion.
- Control/safety: independent fake actuators, deadlines, faults, no automatic resume.
- Simulation: real action-dependent frames, multiple layouts and style variants;
  no evaluator ground truth in controller input.
- Recording: source/overlay/CSV identity and timing, including variable frame rate.
- Web/offline: API failures, slow clients, iPhone Safari, cold startup without network.

Report FPS and p50/p95/p99 latency separately. Replay accuracy needs labels; laps and
off-track claims require closed-loop ground truth or physical evidence. Unlabeled
video coverage is not accuracy. A synthetic HEVC encode/decode test does not prove
the manufacturer's live stream or latency.

## Physical progression

Camera preview regression: continuous MJPEG delivery, browser Stop signaling,
continuous-vs-explicit-duration stop reasons, and actual Windows CMD launch from a
different directory without PowerShell. These use generated files/loopback HTTP only.
The owner-saved physical report confirms a successful one-minute H.264 camera test;
no physical motor test is implied. Synthetic local MJPEG delivered approximately
21.6 FPS in a two-second run; actual browser/camera smoothness needs owner retesting.

Camera only → elevated-wheel steering/throttle/stop with authorization → communication
loss verification → low-speed floor tests → track calibration → autonomous races.
The underside power switch and roof contacts are user-reported hardware observations.
Camera power appears shared but has not been electrically verified. No physical
test has been performed by the assistant.
