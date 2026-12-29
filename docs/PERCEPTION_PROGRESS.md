# Perception development evidence

Status: this file describes the first versions. The final detection measured the lane in
1496 of 1501 frames of the four-lap run (RACE_RESULTS.md).

Both contrast polarities are evaluated with local illumination compensation,
perspective-dependent filter scale, dashed-component association, boundary geometry
and temporal agreement. Road membership is a corroborated corridor, not a color
classification. Inside and outside a handmade track can have identical colors.

Cold acquisition requires several consistent fresh frames and near-field evidence.
The pipeline rejects weak reflections, crossed/off-vehicle corridors and transverse
marks. Component orientation is checked nearby: distant longitudinal dashes become
visually horizontal under perspective, so distant image-axis tests are inappropriate.
Association uses vectorized predecessor scoring to avoid a large Python inner loop.

Semantic output distinguishes measured center (yellow), inferred center (orange),
predictions (cyan), observed boundaries (magenta), inferred road (teal) and unknown
space (dark). Model-derived missing boundaries are dashed orange, never presented as
observed edges. The controller trajectory is separate from all detected markings.

Fresh paired boundaries bridge short dash gaps. With actual camera-plane calibration,
a second expert learns road width from observed center/boundaries and can temporarily
infer center from one currently visible continuous boundary. It cannot bootstrap
without prior road evidence, cannot drive from a frozen old image, and expires its
width model after two seconds without renewed measured width. No route/map enters
this expert. Image-space operation remains available without metric calibration.

The original prototype accepted 160/1505 frames of a complete no-track room clip.
Subsequent full sequential validation rejected all 1505 frames after the geometry,
contrast, temporal and near-field orientation changes. This is evidence on one
known negative source, not a general false-positive guarantee. Private reports retain
failures and code hashes. Independent sparse samples are bootstrap evidence only;
benchmark_video.py measures complete sequences. External demo videos are not FPV
navigation benchmarks. Reference media and derived private images remain ignored.

Twenty-three tests cover white/pink/dark same-surface roads, illumination gradients,
unknown frames, temporal acquisition, expiring inference, adjacent/transverse marks,
and metric width/single-boundary behavior. Simulation currently completes fast oval
laps but still stops in some hairpins/decorated scenarios. Coverage is not labeled
geometric accuracy; held-out physical footage and supervised track tests remain due.
