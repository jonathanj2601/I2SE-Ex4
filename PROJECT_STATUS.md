# Project status

Updated: 28 December 2026. Workspace: C:\University\I2SE-Ex4.
Branch: main. Origin: https://github.com/jonathanj2601/I2SE-Ex4.git.

## Completed and committed

- 845d221, 6d5a127, aef334d and camera fix 498241d individually approved and pushed.
- Reference/photos, local profiles, venv, wheels, recordings and reports ignored;
  no private material tracked. Original reference material preserved.
- Python 3.13.5 venv; 26 hash-locked distributions and offline wheels verified.
- Timestamp-preserving H.264/HEVC acquisition, network opt-in and camera-only tool.
- Camera fix: MJPEG, continuous default, stop reasons and CMD without PowerShell.

## Actual validation

- Full suite: 53 tests passed plus six subtests; one upstream TestClient deprecation.
- Imports, pip check, offline resolver and synthetic H.264/HEVC/VFR tests passed.
- Eleven private videos decoded end to end. Full sequential perception evaluation
  of the eight track FPV sources and no-track negative is running.
- Owner-operated camera: H.264, 1280x720, 1491 frames, 24.997 source-PTS FPS,
  zero interruptions. The old configured 60-second timeout ended that test.
- Generated localhost MJPEG delivered about 21.6 FPS. Physical browser smoothness,
  Stop and operation beyond one minute require an owner-operated retest.
- Nine synthetic 60-second trials: a valid lap in each oval appearance (white
  38.15 s, pink 38.75 s, dark 57.25 s), zero off-track events. Other six cases stopped
  without a lap. Subsequent sharp-turn fixes remain under evaluation.

## Working tree implementation, not yet committed

- Dual-polarity dashed chains, fragmented boundaries, semantic view, bounded
  inference and temporal/single-edge support. Nine synthetic perception tests.
- Predictive control, calibrated pure pursuit, packet encoder and mock safety
  supervisor. Eleven control/safety tests; no physical sender.
- Three-layout/three-style procedural FPV simulator with delays, evaluator-only
  truth and seven tests. No physical fidelity or universal lap success claimed.
- Bounded asynchronous decoded-pixel-lossless original, annotated MP4, exact
  time,frame,wheel,speed CSV, manifests and source-failure finalization.
- Local dashboard for simulation/replay, semantic views, countdown, recording
  history and stop. Physical racing remains locked.

## Exact next steps

1. Approve perception and control/safety commits separately. Later approve simulator,
   recording and dashboard commits with exact file lists. Each push needs approval.
2. Finish sequential metrics, inspect failures and label geometric targets; improve
   sharp-turn/distractor handling without accepting no-track scenes.
3. Complete encoded-stream recording, recording controls, visible iPhone/FPV sync
   and queue/deadline fault tests. Preserve native resolution and source timing.
4. Complete calibration, process-isolated supervision/transport and integrated
   physical modes. Mock-test failures before requesting any physical motion.
5. Owner verifies camera retest, lens/pose calibration, secured-wheel steering,
   neutral, emergency stop and link-loss behavior. All assistant hardware access
   and motor commands require explicit authorization.
6. Verify offline iPhone USB dashboard access, offline restart and restore. No network
   or firewall changes without approval.
7. Finish held-out benchmarks, actual races and external iPhone video, traceability,
   demonstration guide and honest submission conclusions.

Physical driving and firmware watchdog remain untested. Synthetic laps are not
physical evidence. All motion needs approval and deliberate arming; faults and
reconnection must never resume a race automatically.
