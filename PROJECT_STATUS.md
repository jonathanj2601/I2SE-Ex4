# Project status

Updated: 28 December 2026. Workspace: C:\University\I2SE-Ex4.
Branch: main. Origin: https://github.com/jonathanj2601/I2SE-Ex4.git.

## Completed

- Approved commits 845d221, 6d5a127 and aef334d have been committed and pushed
  with separate approvals. Remote main was verified at aef334d.
- Entire reference directory, photos, venv, wheelhouse and generated reports ignored;
  no private files tracked. Original reference materials preserved.
- Local Python 3.13.5 venv; 26 hash-locked distributions installed from wheelhouse.
- Timestamp-preserving video reader; explicit opt-in before any network source.
- Standalone camera-only diagnostic with local browser preview, unique reports,
  per-frame timing diagnostics, rotation and isolated capture worker. No motor sender.
- English requirements/design documents and Hebrew physical-camera instructions.

## Measured validation

- 21 tests passed before the latest evidence gate, plus six unittest subtests;
  the five synthetic perception tests also pass after that gate. Environment/video
  subset: 11 tests; camera-only subset: five tests.
- Imports and pip check passed; offline dependency resolution dry run passed.
- Actual synthetic H.264 and HEVC encode/decode and variable-PTS tests passed.
- All eleven private reference videos decoded end to end. This is decoding evidence,
  not perception accuracy or physical-driving evidence.
- Owner-operated physical camera report verified: H.264, 1280x720, 1491 frames,
  about 24.997 source-PTS FPS, zero interruptions; the old 60-second timeout ended it.
  Steering, throttle, stopping and firmware watchdog: NOT tested.
- Windows restart and clean offline restore: pending.

## Current uncommitted implementation

- Camera fix: persistent MJPEG instead of 250ms JPEG polling, continuous default,
  explicit stop reasons, separate HTTP-delivery counters and a Python-based CMD
  launcher without PowerShell policy changes. Focused acquisition/video suite:
  14 tests passed. Local generated MJPEG: about 21.6 delivered FPS. Physical browser
  retest remains required; no assistant hardware connection was made.
- Predictive image-space and calibrated pure-pursuit controllers; normalized packet
  encoder; mock-actuator safety supervisor with expiry, latching, stop and fault tests.
- Original procedural FPV simulator, vehicle/actuator/camera delays, three geometries
  and three appearances, evaluator-only truth and overview trajectory.
- Offline analysis/annotations; bounded asynchronous lossless decoded-source NUT,
  overlay MP4, required four-column CSV, separate diagnostics and session manifest.
  Lossless pixels, variable PTS and finalization after source failure tested.
- Local responsive dashboard, simulation/replay, preview views, recording history,
  countdown and stop. Physical race mode remains explicitly locked.
- Full suite passed 45 tests before the latest four camera regressions were added.
  Nine 60-second synthetic trials: one valid lap on dark oval; the other eight did
  not complete a lap, generally stopping on lost visual evidence. Not racing-ready.

## Perception limitations

An image-only contrast/dashed-chain baseline and semantic diagnostics now exist.
Five synthetic tests cover white/pink/dark same-color surfaces and unknown states.
Sampled validation exposed false positives on the no-track clip. Fragmented-boundary
reconstruction and near-anchor checks now reject all 18 sampled no-track frames
while accepting 6–9/18 samples per decorated-dark source and 7–14/18 per white-track
source in the latest run. This is not labeled accuracy. The baseline is incomplete
and not suitable for physical driving; sequential tracking still stalls simulations.
Next: improve fragmented-boundary support without losing negative-case rejection,
then label/measure geometry, inspect output and evaluate sequential tracking.

## Git next steps (explicit approval required)

1. Camera-preview fix is the next proposed logical commit, after owner review.
2. Perception, control/safety, simulator, and recording/dashboard remain distinct
   subsequent commit milestones with tests and documentation, each requiring approval.
3. Every new push requires separate explicit approval; no blanket Git authorization.
4. Never stage reference, local profiles, wheels, recordings or generated reports.

## Exact implementation next steps

1. Owner reruns scripts\camera_preview.cmd to verify MJPEG smoothness, browser Stop,
   and operation beyond one minute. Assistant does not connect to the car.
2. Implement adaptive marking/boundary perception, near/mid/far geometry, temporal
   continuity and measured/inferred/predicted/unknown semantic output.
3. Evaluate all eight track FPV videos and the no-track negative; use external
   demonstration videos only for external observations. Quantify labeled geometry
   separately from unlabeled coverage; inspect overlays visually.
4. Implement image-space predictive baseline, calibrated controller and independent
   safety supervisor with mock actuators and fault injection before physical motion.
5. Implement closed-loop camera/dynamics simulation with white, pink and decorated
   dark styles, multiple procedural layouts and evaluator-only ground truth.
6. Implement mobile web interface and nonblocking original/annotated FPV plus exact
   time,frame,wheel,speed CSV. Preserve resolution/PTS, finalize on disconnect, and
   add session IDs/start-stop controls and visible countdown/synchronization marker.
7. Owner records an additional external iPhone video of actual autonomous driving;
   synchronize a visible event in both recordings. Physical evidence remains pending.
8. Complete benchmarks, offline startup, calibration, operational/demo guides,
   traceability and honest race results/conclusions. No planned feature is omitted.

Physical tests available today until approximately 19:00 and again tomorrow.
Vehicle underside switch and roof-powered camera are user observations; actual
electrical behavior remains unverified. All motion needs explicit authorization and
deliberate arming; faults/reconnection must never resume motion automatically.
