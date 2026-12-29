# Training, tuning and benchmarks

This is a classical vision/control system, not a trained neural network. Training
means selecting documented perception, camera and dynamics parameters against
reproducible data and measuring the result. No downloaded weights or external model
service is required. All eight supplied FPV sources are development data; previous
inspection/tuning means they must not be relabeled as independent held-out data.
Use new on-site recordings and different procedural seeds for independent validation.

Tune perception/association without accepting the no-track negative. Then tune
steering sign/deadband/gain and effective response before increasing speed. Compare
image-space control, calibrated baseline and predictive speed at identical ceilings.
Record complete runs, including stops/departures, rather than selecting only fast
successful laps. RACE_RESULTS.md retains both improvements and unfinished scenarios.

```bat
run.cmd simulate --layout all --style all --strategy both --max-throttle .65 --acceleration-rate 1.5
run.cmd simulate --layout hairpin --style all --strategy image --wheelbase .04 --max-steering .65
run.cmd simulate --layout all --style all --stress --seed 2
.venv\Scripts\python.exe scripts\benchmark_video.py
```

Reports include configuration, code hashes, valid lap times, mean/max speed,
departures, automatic stops, human interventions (zero only in these synthetic
runs), steering stability and compute latency. Changed dynamics are sensitivity
tests until physically measured. Stress textures add original arrows/checks,
illumination and crease shadows without copying private reference pixels; they do
not model actual three-dimensional folds or prove real robustness.

The final controller was tuned on the real car's recordings: delay and steering response
were fitted from three runs, each change was replayed on earlier recordings and driven in
the photo-based simulation (`scripts/simulate_photo_track.py`, needs private track photos),
and only then tried on the car. The benchmark is laps in 60 seconds, lap time and the
smallest distance to a line; results are in RACE_RESULTS.md.

Physical tuning is progressive and supervised. Measure actual neutral, sign,
proportional range, deadband, gyro-influenced response, delay and stopping. Static
image-space control remains useful before metric calibration; it cannot claim
metric speed/stopping distance. Metric planning requires verified scale/dynamics.
