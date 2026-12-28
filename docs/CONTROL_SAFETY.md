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
rearming are separate operator actions. Its independent thread is a baseline;
production physical supervision still requires process isolation and verification.

Sixteen tests exercise direction, curvature-dependent speed, parameter validation,
packet layout, arming, expiry, stale timestamps and failed sends. Packet encoding
is pure computation with no I/O. No physical UDP sender is included in this milestone.

Predictive metric speed planning adds separate stopping-distance and upcoming-curve
tests. Its model assumptions and baseline comparison are described in RACING.md.
Packet offsets and neutral values remain starter-derived claims. No physical
steering, throttle, neutral or firmware watchdog has been verified.

Before physical motion, measure steering direction/gain/deadband, effective gyro
response and stopping with secured wheels and the underside switch within reach.
Loss of WiFi prevents software from delivering neutral: a firmware watchdog or
independent cutoff must be demonstrated before floor driving. No automatic resume.
