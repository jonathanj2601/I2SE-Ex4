# Project rules for Claude Code

Autonomous FPV RC car (university Exercise 4). See README.md, docs/ARCHITECTURE.md
and docs/CONTROL_SAFETY.md for the design; do not duplicate them here.

## Language
- Talk to Jonathan in Hebrew: direct, practical, with exact Windows CMD commands.
- Code, identifiers, comments and commit messages stay in English.

## Environment
- Windows 11. Use the existing `.venv\Scripts\python.exe`; do not recreate the
  environment, reinstall dependencies or migrate frameworks without a proven need.
- The driving application must work fully offline (the car's WiFi has no internet).

## Hardware safety (never do these)
- Never connect to the car, open its RTSP camera, send UDP commands, arm it, change
  WiFi, or run a hardware probe with `--execute`. Jonathan operates the hardware.
- Never mark a hardware check as verified, or edit the local calibration profile,
  without his explicit approval.
- Never weaken the emergency stop, watchdog, arming, freshness limits or fault latch,
  and never raise the throttle byte above 144 without explicit approval.
- No unconditional minimum speed: no reliable track evidence means neutral.

## Evidence
- Real recordings are the primary validation source. Never modify originals.
- Analyze videos and large CSV/JSONL files with scripts, not by loading them whole.
- Keep these apart: offline perception replay, offline controller replay, closed-loop
  simulation, real physical test. Software passing never means a physical pass.
- One focused change at a time, measured before/after. Keep perception and control
  changes in separate commits.

## Tests
- Full suite: `.venv\Scripts\python.exe -m pytest -q`
- Real-footage tests are skipped unless `RACECAR_REAL_TRACK_VIDEO` points to a private
  local recording. Check that a new test cannot reach hardware before running it.

## Git
- Work on `claude-debug`: small tested commits, pushed to origin after each one.
- Never push to main, force-push or rewrite history. Merge only when asked.
- Before every commit confirm that nothing from `recordings/`, `reports/`, `local/` or
  `reference/`, and no secrets or large files, is staged.
