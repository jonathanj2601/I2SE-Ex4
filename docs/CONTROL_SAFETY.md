# Control and safety baseline

Normalized steering is -1 left to +1 right; throttle is a forward request from 0 to
1, not measured vehicle speed. Wheel in the overlay/CSV is 0–100 with center 50.
The image-space controller selects near/middle/far evidence and adjusts lookahead,
steering and speed for curvature and confidence. A static normalized-image-to-ground
homography enables metric pure pursuit. Simulator calibration describes only its
camera; it must not be copied to the physical car.

Steering has a slew limit and deadband. Acceleration is limited, while a stop bypasses
smoothing. Inferred paths have a lower throttle cap. Predicted, unknown, malformed
or low-confidence observations produce immediate neutral requests. Commands expire
in 150 ms by default rather than surviving a blocked vision worker indefinitely.

The mock-tested supervisor defaults to DISARMED, requires deliberate arming, and
handles race deadlines, stale/future frames, expiry, communication failure,
emergency stop and shutdown. Faults latch even during cleanup. Clearing a fault and
rearming are separate operator actions. Simulation uses an independently scheduled
thread. ActuatorProcess runs the same supervisor in a spawned interpreter, observes
producer death, and expires commands independently of vision/native decoding/UI.

Sixteen tests exercise direction, curvature-dependent speed, parameter validation,
packet layout, arming, expiry, stale timestamps and failed sends. Packet encoding
is pure computation with no I/O. The separate UDP transport is constructed only
after explicit authorization, operator presence and profile verification. No test
has contacted the physical vehicle: transport tests inject fake sockets and process
tests write a journal instead of sending network commands.

Predictive metric speed planning adds separate stopping-distance and upcoming-curve
tests. Its model assumptions and baseline comparison are described in RACING.md.
Packet offsets and neutral values remain starter-derived claims. No physical
steering, throttle, neutral or firmware watchdog has been verified.

Four additional tests exercise authorization before socket creation, proportional
byte mapping, unverified-profile rejection, independent stale-command/frame stopping,
and producer-process death. A successful UDP send is not an acknowledgment of car
state. Shutdown neutral packets are best effort; a verified firmware watchdog or
physical cutoff remains essential if the radio link disappears.

Copy configs/hardware.example.json privately under local/ and enter actual supervised
measurements and evidence. The template deliberately contains false verification
flags and null dynamics; it cannot arm a vehicle. Its starter-derived bytes are not
verified hardware settings. Never mark flags true to bypass missing tests.

Steering request 1 maps to the configured steering_limit fraction of the verified
byte span. Throttle request 1 maps to throttle_limit of its verified span. Physical
maximum steering angle and speed must describe these post-limit ranges; changing
the limits invalidates that dynamics calibration. Runtime also requires actual
lens and ground-plane files and a fresh ARM REAL CAR acknowledgment for each race.

Before physical motion, measure steering direction/gain/deadband, effective gyro
response and stopping with secured wheels and the underside switch within reach.
Loss of WiFi prevents software from delivering neutral: a firmware watchdog or
independent cutoff must be demonstrated before floor driving. No automatic resume.

Image-space operation requires verified camera orientation, neutral, steering/throttle, emergency stop and link-loss behavior. Full optical/ground/dynamics calibration is an additional metric-mode gate, not a prerequisite for the approved image-space baseline. Bounded secured-wheel probes are separate from autonomous floor driving, require explicit manual execution and never mark physical results verified automatically.
