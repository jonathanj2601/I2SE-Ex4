# Architecture

## Boundaries

`acquisition` provides image data and source/local timestamps. `perception` produces
geometric evidence and uncertainty. `planning/control` select a local target and
normalized steering/throttle. `hardware` owns packet encoding and an independently
scheduled safety supervisor. `simulation` supplies only camera observations to the
controller; its ground truth belongs to the evaluator. `recording` and `web` consume
snapshots without blocking control.

The package currently implements foundational contracts and environment diagnostics.
The component names below describe the approved design, not finished modules.

## Contracts

- Steering is normalized: -1 left, 0 centered, +1 right. Throttle is 0 stopped
  through 1 forward. These are requests, not measured speed or wire bytes.
- Every motion request has a monotonic creation time and exclusive expiration.
- Source PTS is distinct from local receive and processing timestamps. Missing PTS
  is represented explicitly; finite negative PTS from media containers is allowed.
- Perception will distinguish observed, inferred, predicted and unknown portions.
- Pixel geometry is the useful baseline before metric camera calibration exists.

## Perception decision

White and pink handmade tracks can have identical colors inside and outside the
road. Therefore surface segmentation cannot define road membership by itself.
Candidate marking contrast, continuous boundary geometry, dashed chains, local
connectivity and temporal continuity define the selected corridor. Two contrast
polarities are scored with hysteresis. Unknown/occluded frames must not trigger
automatic appearance recalibration. Track layout is never memorized.

The semantic representation will use consistent artificial colors while retaining
uncertainty. A trajectory is a separate estimate, not a measured road marking.

## Timing and isolation

One ingest session serves perception, recording and preview. Control consumes the
latest decoded frame; encoded inter-frame dependencies cannot be dropped blindly.
A capture process can be terminated if a native decoder blocks. The actuator
supervisor must expire requests even while capture, perception or the UI is stalled.
Video/CSV recording has bounded asynchronous work and explicit drop/fault accounting.

## Safety

Initial state DISARMED. Deliberate arming precedes physical motion. Faults latch;
reconnection never rearms. UI stop and local stop override smoothing. A working
network allows best-effort repeated neutral packets, but complete link loss requires
a verified firmware watchdog or a physical cutoff. None has been measured yet.
No physical sender is constructed by environment inspection or camera-only mode.

## Network

The laptop is the car's sole assumed WiFi client and sole video-stream client.
iPhone USB tethering is a candidate separate dashboard link. Safari-to-Windows
reachability and operation without cellular service are not verified. No bridge,
router changes, firewall changes or simultaneous wireless capability is assumed.

## Calibration

The 120-degree manufacturer claim does not identify a lens model. Compare calibrated
pinhole distortion and fisheye models on held-out views. Live and app recording may
have different resolution/crop. Proportional input and gyro stabilization require
measuring effective steering gain, deadband, lag and speed dependence.
