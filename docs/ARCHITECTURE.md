# Architecture

The implementation runs from a source checkout with local Python wheels and local
frontend assets. No cloud/model service or internet connection is needed at runtime.

```mermaid
flowchart LR
  Camera[One FPV source] --> Demux[PyAV demux/decode]
  Demux --> Original[Bounded original-packet recorder]
  Demux --> Latest[Latest decoded frame]
  Latest --> Correct[Optional calibrated lens/orientation correction]
  Correct --> Vision[Contrast + geometry + temporal perception]
  Vision --> Control[Predictive steering and speed envelope]
  Control --> Lease[Expiring normalized command]
  Lease --> Safety[Independent actuator process]
  Safety --> UDP[Calibrated UDP transport]
  Demux --> Every[Every-frame recording queue]
  Control --> Timeline[Timestamped decision timeline]
  Timeline --> Every
  Every --> Evidence[Overlay + native-rate CSV + diagnostics]
  Vision --> Preview[Latest-only JPEG encoder]
  Preview --> Web[Local MJPEG dashboard]
  Web --> Stop[Priority stop event]
  Stop --> Safety
  Sim[Procedural simulator FPV] --> Latest
  Sim -. evaluation only .-> Results[Laps + whole-footprint containment]
```

Camera runs, video analysis and the photo-based simulation use the same RoadPerception
and FloorController classes (`perception/vision.py`, `control/floor.py`); this pair drove
the car. The older PredictiveController serves the procedural simulator and the optional,
never physically used metric mode. A static camera homography is calibration, not a map.
No route coordinates, simulator position/speed or lap truth enter driving decisions.

## Data and timing

FrameStamp separates source PTS from local monotonic arrival. Source timing is
retained for video/CSV; monotonic time governs freshness, deadlines and command
expiry. CameraRun continuously drains the source in a capture thread. Control reads
one latest frame; skipped control frames are counted. Native recording independently
receives every decoded frame. A bounded annotation worker waits briefly for the
matching decision; skipped frames explicitly use a prior valid request and label
held evidence. It never invents a newly measured centerline for a skipped frame.

PacketTap/FrameTap detach safely during recording changes. Disk writing and segment
finalization run separately. Queue saturation and writer/manifest errors are faults,
not silently accepted frame loss. Known codec reorder buffers are drained on stop.
The original master remains unmodified; rectification/rotation belong to derivatives.

Native camera reads have timeouts. If a native capture thread cannot exit, restart
the application before reconnecting. The actuator process remains independent and
expires requests even if vision/native decoding/UI is blocked. This is fail-safe
software behavior, not proof the car firmware obeys neutral after a lost radio link.

## Safety and capabilities

```mermaid
stateDiagram-v2
  [*] --> DISARMED
  DISARMED --> ARMED: deliberate authorization + verified profile
  ARMED --> RUNNING: first fresh command
  RUNNING --> STOPPED: operator stop / race deadline
  RUNNING --> FAULT: stale frame / expired command / communication failure
  FAULT --> DISARMED: explicit fault clearance
  STOPPED --> ARMED: new deliberate arming
```

Default dashboard startup cannot open the camera or construct a motor transport.
Camera capability requires a known source and explicit authorization. Camera-only
mode has no actuator factory. Physical racing additionally requires operator
presence, an actually verified private profile and fresh ARM REAL CAR confirmation.
Faults latch across runs until explicitly cleared. Basic verified hardware can use
image-space control; metric control additionally requires lens/ground/dynamics data.

Normalized steering is -1 left to +1 right. Wheel display/CSV is 0–100, centered at
50. Throttle is a normalized forward request, not measured speed. Verified actuator
ranges/deadbands map requests into packet bytes. Model speed is labeled as an
estimate. Firmware watchdog behavior and physical stopping distance need observation.

The laptop is the sole car WiFi client. iPhone dashboard access uses a separately
verified local link; USB tethering reachability is not assumed. Default binding is
localhost. Explicit private-interface binding requires an access code. No automatic
bridging, firewall changes, driver installation or public binding is performed.
