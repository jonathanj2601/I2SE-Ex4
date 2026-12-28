# Project status

Updated 28 December 2026 after the integrated camera failure investigation.
Workspace C:\University\I2SE-Ex4; branch main; origin https://github.com/jonathanj2601/I2SE-Ex4.git.

## Current objective

There is no competitive race tonight. Complete reliable autonomous assignment laps
within 60 seconds and record the required FPV/annotated/CSV plus external iPhone
video. Priorities: reliable camera integration, track detection, verified stopping,
then stable driving. No additional racing optimization or feature expansion.

## Latest camera findings and fix

- Owner's standalone report camera_20261228_183955_d498b6af: first decoded frame
  has no PTS, followed by a healthy stream; 1429 total frames, about 25 FPS and
  zero interruptions. The integrated code previously rejected that first frame.
- Untimed startup now stays visible without entering perception/CSV or inventing
  source timestamps. Cadence stability requires eight valid increasing timestamps.
- Preview/disarmed startup tolerates waiting for decode; opening/read budgets are
  10/5 seconds. Armed driving retains 200 ms frame deadline, expiring commands,
  independent actuator supervision, fault latch and no automatic reconnect/resume.
- Native timeout messages identify opening versus decoding. One older standalone
  report also has a timeout after 1075 frames, so actual connection reliability
  remains a physical retest gate, not a proven software-only fault.
- Recording waits for a timed keyframe and explicitly reports untimed startup
  exclusions. Missing timing inside an active segment remains an error.
- Exact Hebrew retest steps: docs/CAMERA_RETEST_HE.md. No motor flags required.

## Validation

- Complete suite after camera fix: 119 passed plus six subtests in 26.61 seconds.
  One additional armed frame-gap regression added afterward passed independently.
  One non-failing upstream Starlette/httpx deprecation remains.
- Coverage includes delayed first decoded frame, untimed startup, duplicate PTS,
  native-rate recording with explicitly excluded untimed prefix, complete web
  camera-preview lifecycle, and strict missing-PTS/frame-gap stops when armed.
- All new tests use local media/fake readers and journal actuators: no car sockets.
- Owner's real standalone camera preview works. Integrated fix has NOT yet been
  physically retested; software tests do not establish physical driving readiness.

## Existing implementation preserved

Offline Windows launchers and locked dependencies; geometric dual-polarity track
perception/semantic diagnostics; predictive steering/adaptive speed; guarded UDP
transport and independent supervision; private calibration tools; local dashboard,
recording controls, original packet copy, annotated native-rate video and CSV;
simulation/benchmarks; assignment/Q&A audit, architecture, README and AI disclosure.
Some tight/decorated synthetic tracks still stop without completing laps. Simulated
lap results are not physical evidence. No assistant motor commands were issued.

## Exact next steps

1. Owner runs integrated camera preview for 180 seconds with recording OFF, then
   a 60-second preview with recording ON; verify artifacts using verify-recording.
   Close the standalone client first. Use docs/CAMERA_RETEST_HE.md.
2. Review real annotated/semantic views on the actual track. Fix measured perception
   failures before motion; do not infer success from synthetic appearance alone.
3. With separate explicit motor approval and secured wheels, verify neutral,
   steering direction/range, throttle/deadband, emergency stop, watchdog/WiFi loss
   and camera orientation. Save observed results; never bypass profile checks.
4. Verify floor stopping, then short low-limit supervised autonomous runs. Aim for
   reliable contained laps, not speed records. See docs/FINALS_HE.md.
5. Record original FPV, overlay, CSV and manual external iPhone video with a shared
   visible event. Verify artifacts and document actual results before submission.
6. iPhone USB/offline dashboard reachability remains physically unverified. Laptop
   use plus manual external filming is available; smartphone acceptance is separate.

## Git and privacy

Routine staging/commits/normal pushes are owner-authorized, subject to platform
permission prompts. Previously interrupted milestones were completed as separate
commits. All eight pending implementation milestones through camera fix d6babb2
were pushed normally to origin/main; matching local/remote heads and a clean working
tree were verified. This documentation update records that completed handoff.
Reference, images, recordings, profiles, credentials, wheels and reports remain
private/ignored. No force pushes, destructive Git changes or system security changes.
