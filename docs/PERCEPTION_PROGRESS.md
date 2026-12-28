# Perception development evidence

Status: experimental, not approved for physical control.

The image-only pipeline evaluates both local contrast polarities, associates dashed
components into a geometric chain, reconstructs fragmented boundaries, and checks
near-field anchoring and temporal agreement. Road membership is the corroborated
corridor, not a surface-color classification. White/pink surfaces can have the same
color inside and outside the road. No route coordinates enter perception.

Semantic colors distinguish measured center markings (yellow), boundary-derived
center inference (orange), short predictions (cyan), boundaries (magenta), inferred
road surface (teal) and unknown space (dark). These are evidence classes, not a
trained pixel classifier or calibrated probabilities. The trajectory is separate.

Fresh two-sided boundaries can bridge a dash gap for at most 0.5 seconds after a
measured chain. Inference cannot bootstrap a track or extend its own expiry. The
controller caps inferred-path throttle and stops for predicted/unknown states.
A recently acquired chain can continue with one visible boundary when measured
positions agree temporally; a single edge cannot initialize tracking. Weak subpixel
components are excluded during tracking to avoid taking over the near-field anchor.
Temporal agreement also penalizes abrupt changes to an adjacent segment.

Nine synthetic tests cover three appearances, blank frames, inference expiry,
single-boundary acquisition rejection and an adjacent-chain negative. Independent
sampled acquisition rejects all 18 no-track samples and accepts 6–9/18 per decorated
dark source and 7–14/18 per handmade-white source. Counts are unlabeled coverage,
not accuracy. Full sequential validation and labeled geometric errors remain due.
External videos are not FPV navigation benchmarks.

The first prototype accepted 17/18 no-track samples and was rejected. A later gate
rejected every decorated-dark sample; fragmented-boundary reconstruction improved
that limitation. Filtering weak components during acquisition increased false
positives and was rejected; that filter now requires a fresh acquired track.

scripts/benchmark_perception.py evaluates independent private samples;
scripts/benchmark_video.py evaluates every frame of local sources. Outputs stay in
ignored reports/. Public synthetic fixtures contain no private image pixels.
Camera distortion, folds, finish markings, decorations and long dash gaps still need
stronger validation. The baseline can stop in sharp simulated turns; a safe stop is
not a successful lap.
