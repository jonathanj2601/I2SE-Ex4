# Project status

Updated: 27 December 2026. Workspace: C:\University\I2SE-Ex4.
Branch: main. Origin: https://github.com/jonathanj2601/I2SE-Ex4.git.

## Completed

- Approved foundation commit: 845d221. No push has been performed by the assistant.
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
- Physical camera, steering, throttle, stopping and firmware watchdog: NOT tested.
- Windows restart and clean offline restore: pending.

## Uncommitted perception experiment

An image-only contrast/dashed-chain baseline and semantic diagnostics now exist.
Five synthetic tests cover white/pink/dark same-color surfaces and unknown states.
Sampled real-video validation exposed false positives on the no-track clip. Requiring
boundary corroboration now rejects all 18 sampled no-track frames, but also rejects
all 54 sampled decorated-dark-track frames. White-track measured coverage is 10–13
of 18 samples per video. This is not labeled accuracy. The baseline is incomplete,
not suitable for driving, and is excluded from the two currently proposed commits.
Next: improve fragmented-boundary support without losing negative-case rejection,
then label/measure geometry, inspect output and evaluate sequential tracking.

## Git next steps (explicit approval required)

1. Commit offline environment/video decoding as one logical milestone.
2. Commit camera-only diagnostic, its tests and operating instructions separately.
3. First push proposed separately: existing approved foundation commit 845d221 only.
   Additional commits require another explicit push approval.
4. Never stage reference, local profiles, wheels, recordings or generated reports.

## Exact implementation next steps

1. Owner runs scripts\camera_preview.cmd after manually joining car WiFi; inspect
   reports/camera_*/camera_report.json. Assistant does not connect to the car.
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
