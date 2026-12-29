# AI usage log

The student is responsible for understanding, reviewing and defending submitted code.
AI-generated changes receive the same functional, safety and test review as other code.

| Date | Assistance | Human decisions / verification |
|---|---|---|
| 2026-12-27 | Codex assisted with requirements analysis, local reference inspection, architecture and risk analysis | Owner reviewed and approved Phase 2; no physical experiments claimed |
| 2026-12-27 | Codex prepared project foundation, dependency declarations, shared contracts, diagnostics, tests and initial documents | Package installation separately authorized; commits and pushes still require individual approval |
| 2026-12-27 | Codex implemented timestamp-preserving local/RTSP acquisition, offline dependency lock and camera-only diagnostic | Owner approved foundation commit 845d221 and venv installation; 16 automated tests pass; no physical connection or driving performed |
| 2026-12-28 | Codex inspected the owner's saved physical camera report and replaced JPEG polling with MJPEG; removed PowerShell from the CMD launcher | Owner performed the camera test. Assistant used local fixtures/HTTP only; no new physical connection or motor command |

Private assignment documents, photos and videos are not included in this repository.
Actual tests, benchmark reports and later changes will be recorded as work progresses.
No test results, physical race results or Git history are generated speculatively.
| 2026-12-28 | Codex implemented adaptive perception, synthetic closed-loop racing, speed/braking planning, offline calibration, process-isolated supervision, guarded transport, native-rate recording and the local web interface; reviewed original requirements and Q&A | 112 tests and six subtests passed; simulated results documented separately. All actuator tests used fake sockets/journals. No assistant connection or motor command to the real car. Owner still must verify controls, stopping, network and actual races. |

On 28 December, Codex compared the owner's successful standalone camera report
with integrated capture, identified the real untimed first frame and overly strict
startup wait, and added targeted preview/recording regressions. Full suite: 119
passed plus six subtests; an additional armed frame-gap regression passed separately.
All assistant tests were local/fake; real integrated retesting remains owner-operated.
The owner clarified that reliable assignment completion, rather than competitive
speed, is now the objective. No new simulation optimization or physical motor work.

On 29 December, Claude Code (Anthropic) worked on the branch `claude-debug`:
analysis of the recorded runs, lane detection on the floor plane, the floor controller,
speed control, the photo-based simulation, the guided session commands, tests and
documents. The owner operated the car in every physical run, reported what happened,
approved each wider steering or throttle range and chose the targets. The assistant never
connected to the car. Claude Code also measured the lap times and lane distances of the
final run from the owner's phone video.
