# Requirement audit against the original assignment and Q&A

Reviewed on 28 December 2026 against the complete locally extracted assignment,
including the Q&A. Raw text/media remain private. This table paraphrases requirements;
it does not reproduce the assignment. Q&A adds another FPV folder, already inspected.

| Requirement | Implementation/evidence | Remaining acceptance gate |
|---|---|---|
| End-to-end autonomous FPV loop | CameraRun, shared perception/controller, independent supervisor and transport; local-video/journal integration tests | Supervised physical run |
| Most valid laps in 60 seconds | Race deadline, valid-lap simulator evaluator, adaptive speed comparison | Actual physical lap count |
| At least one contained lap under 60s | Simulated oval laps below 20s | Mandatory physical lap remains unverified |
| Stay inside outer boundaries | Geometric corridor, uncertainty stops, whole-body simulation containment | Tight turns and physical containment still need validation |
| No human steering/throttle during racing | Automatic controller; operator only arms/stops | Demonstrate unassisted driving externally |
| Changed track/generalization | No route/map input; three layouts/styles and seeded procedural geometry | Some sharp/decorated scenarios still stop; not universally racing-ready |
| Real-time lane-center/Wheel/Speed overlay | Live, offline and recorded annotations; defined normalized units | Owner checks actual camera pose and latency |
| Similar closed-loop FPV simulation | Perspective camera, action-dependent bicycle dynamics, delays and evaluator-only truth | Real dimensions, gyro/steering response and lens calibration |
| Simple smartphone web application | Responsive local UI, fixed mobile Stop, local assets and access code | Actual iPhone USB/offline reachability pending |
| README/problem/scope and repository | Implemented; meaningful milestone history on origin/main | Owner submits link; no automatic form submission |
| SRS | docs/SRS.md and traceability | Physical acceptance evidence |
| Short simulator technical review | docs/SIMULATION_REVIEW.md with alternatives and fidelity limits | No alternative simulator is claimed benchmarked |
| Training/tuning mechanism and benchmarks | Classical parameter tuning, reproducible strategy comparisons, full FPV/negative processing | No neural training claimed; independent real holdout/geometry labels remain limited |
| Testing strategy | Automated component, integration, fault, timing, privacy and offline tests | Physical tests and clean reboot/restore |
| Original video | Same-connection H.264/HEVC payload copy, or documented FFV1 decoded master | Actual live remux test on the owner's camera |
| Annotated video | Native resolution/PTS, detected and inferred geometry, command trajectory/metrics | Record actual race |
| CSV time/frame/wheel/speed at original FPS | Every-frame annotation/telemetry branch even with slower latest-frame control; tested on H.264/HEVC | Confirm one physical session with verifier |
| Perform and record races | Simulation benchmarks implemented; history/downloads | Physical races mandatory and not yet performed |
| In-class recorded demo | Exact Hebrew runbook and sync screen | Required FPV plus manually filmed external iPhone video |
| Framework results/conclusion | Honest measured/simulated results and limitations in RACE_RESULTS.md | Add actual race results after observation |
| Q&A extra FPV material | All eight on-track FPV sources analyzed; two external demos kept separate; no-track negative tested | New on-site footage is the best independent holdout |
| AI disclosure/attribution | AI_USAGE.md and acknowledgments | Owner reviews and understands code before submission |

Additional owner requirements: white/pink same-surface tracks and dark/light-marking
tracks, semantic diagnostics, proportional controls, recording resilience, offline
Windows operation, privacy and a second external video are implemented in software
and/or covered by the explicit physical gates above. Nothing in a passing unit test
is treated as proof of a physical lap, firmware stopping or iPhone network access.
