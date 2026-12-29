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
The owner has since verified neutral, steering, throttle, STOP and link-loss stopping on
the car up to byte 144, and STOP with raised wheels at 152.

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

## Ranges beyond the first bench check

The control packet carries steering and throttle as bytes 0-255; no protocol rule gives
96, 160 or 144. They were this project's first bench limits. The course's starter code
calls steering 64 and 192 "full lock", so 200 and 208 are beyond its documented range;
for throttle it only says to raise 138 slowly.

- `scripts/steering_steps`: raised wheels, motor byte always 128, one approved step at a
  time, 0.8 s. The first step without extra angle, or any doubt, ends the side.
- `floor_measure --wide-steering`: only a byte that passed that check; at most 4 s.
- `floor_measure --above-144`: only 152, after a raised STOP check at the same byte.
- `scripts/build_profile_v2`: writes only `local/hardware-working-car-v2.json`. The
  profile loader refuses wider bytes that are not recorded as measured, and any
  throttle above 152. Its limit rises from 144 to 152 after a recorded lap without a
  fault, the owner's CLEAN LAP and a STOP check. From there only the target speed
  rises, one step after each clean lap: 26/18, 28/20, 29/21, 30/22 cm/s on
  straights/in turns. The throttle limit, and so its STOP check, stay the same.
- `scripts/race_session` orders these tools and skips no confirmation. Each run needs
  its own arming, and a five-minute break follows it.

Speed control: the throttle follows the speed measured from the floor picture. Without a
reliable measurement it never rises, and falls to at most 144 after 0.4 s. A car clearly
above its target coasts in neutral. No motion for 2.5 s at the limit ends the run with a
latched fault.

Watchdog, arming, freshness limits, fault latch and STOP are unchanged.
