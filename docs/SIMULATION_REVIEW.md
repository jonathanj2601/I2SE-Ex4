# Simulator review and implemented approach

The implemented simulator uses an original procedural planar track texture, calibrated
perspective camera rays and bicycle dynamics. Steering response, acceleration,
actuator delay and camera delay are configurable. There are three geometries and
white, pink and decorated-dark styles. White/pink road interiors and exteriors have
the same surface color, so segmentation cannot infer road membership from color alone.

DonkeySim offers Unity rendering and an existing Windows simulator, with substantial
camera/asset/scale adaptation. Gym-Duckietown provides image-based simulation and
randomization but differential-drive dynamics. CARLA provides richer 3D scenes with
a much larger setup and vehicle-scale mismatch. None of those alternatives was
installed or benchmarked in this project. Documentation sources:
[DonkeySim](https://docs.donkeycar.com/guide/deep_learning/simulator/),
[Duckietown](https://docs.duckietown.com/ente/devmanual-software/intermediate/simulation/index.html),
[CARLA](https://carla.readthedocs.io/en/latest/start_quickstart/).

The custom implementation permits CPU/offline iteration and an explicit sensor/control
boundary. It is not photorealistic and does not yet model all folds, lens distortion,
surface slip, obstacles or the physical gyro. Camera parameters and effective dynamics
remain synthetic until physical calibration. A static camera homography is calibration,
not track ground truth. The controller receives image observations and that calibration;
world position, route coordinates, lap progress and off-track truth are evaluation only.

For the real car there is a second, closer simulation, `scripts/simulate_photo_track.py`:
it renders the camera view from photos of the real tracks and uses the measured camera
height, delay, steering per byte and the speed loss in turns. The photos are private. It
showed the late last turn, which was fixed before the four-lap run, but its laps were slower
than the real ones (about 17 s against 13 s).

The overview displays evaluator state and is never a navigation input. Automated tests
verify action-dependent camera images, response delays, deterministic resets and three
closed geometries. Benchmarks run scripts/benchmark_simulation.py and write unique
timestamped report directories. Software simulation time and wall time are distinct;
a slow offline run is not represented as verified real-time control.

Initial nine 60-second trials completed one valid lap in the dark oval case; other
cases stopped after losing center evidence. After adding bounded boundary-derived
center inference, a new white-oval trial completed one valid lap, zero off-track events,
and about 9.09m progress on a 5.72m loop. These are synthetic results, not physical
racing evidence or a success claim across every configuration.
