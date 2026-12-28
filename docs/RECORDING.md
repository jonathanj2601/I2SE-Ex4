# Recording and synchronization

One ingest connection supplies the decoder and optional packet recorder. For H.264
and HEVC, original.mp4 contains the original encoded video payload, remuxed into
fragmented MP4 without video encoding, resizing, rotation or annotations. Codec
payload hashes, PTS/DTS intervals and native dimensions are regression-tested.
Container framing/metadata can differ. Fragmented MP4 may shift all presentation
timestamps by a constant; original.bitstream.json records the measured offset.

Simulation and non-H.264/HEVC input use original.nut, a pixel-lossless FFV1 BGR
master. It preserves native dimensions and supplied presentation intervals at
microsecond precision, normalized to its first frame. It is a decoded-pixel master,
not the original compressed bitstream. NUT playback may require VLC or conversion;
overlay.mp4 is the convenient H.264 annotated derivative.

overlay.mp4 preserves native dimensions, source intervals and known source frame
durations. Unknown durations are estimated and counted explicitly in session.json.
The actual measured 720p/25 FPS live stream is independent of manufacturer app
recording claims; no 1080p upscaling or assumed 20 FPS retiming is performed.

telemetry.csv contains exactly `time,frame,wheel,speed`. Time is seconds from the
first recorded frame; frame is its source/run frame number. Wheel is 0–100 with
center 50; speed is a 0–100 throttle request, not measured physical velocity.
diagnostics.jsonl retains original source PTS and perception evidence separately.
Every segment has an automatic unique session ID, manifest and counts/errors.

SessionRecorder and EncodedRecorder have bounded queues. Enqueue operations do not
wait for the disk. Saturation raises an explicit fault rather than silently losing
frames or holding the control loop. RecordingCoordinator finalizes stopped segments
on a separate executor, allowing control and a new segment to continue. Packet
recording started mid-stream waits for a keyframe; this state is shown in status.
Encoder reordering/start/stop can produce extra original frames around a segment;
the verifier reports the difference instead of inventing telemetry for them.

Run `.venv\Scripts\python.exe scripts\verify_recording.py recordings/<session-id>`
after a recording. It checks CSV columns/order, native dimensions, frame counts,
overlay timing, diagnostic IDs and source-frame correspondence. An actual 32-frame
offline sample passed all checks at 848x478. This is not a physical race recording.

Tests cover lossless pixels, variable timestamps, native 25 FPS durations, H.264 and
HEVC payload/timing identity, finalization after simulated disconnect, bounded-queue
backpressure and nonblocking stop during slow finalization. Complete link loss and
power removal still need physical verification. Normal exceptions finalize existing
media; disk failure, forced process termination or power loss cannot guarantee a
complete final fragment and must be reported as incomplete evidence.

The external iPhone video remains manually recorded. Use the large `/sync` screen
or a common visible card/flash captured by both original recordings. Software
countdown timestamps alone do not establish exposure-time synchronization. Keep
the external video and synchronization measurements with the session privately.

Native camera recording now has its own every-frame annotation queue and timestamped decision timeline. Slow control does not reduce CSV/overlay FPS. Frames without a new decision explicitly retain valid prior requests and predicted evidence. Controlled H.264/HEVC shutdown drains decoder reorder buffers; tests compare exact source/CSV frame counts. Manifest/disk errors propagate as recording faults.

RTSP can supply an untimed startup prefix. The encoded recorder waits for a timed
keyframe and reports skipped_untimed_startup_packets; the annotation branch reports
untimed_startup_frames_excluded in session metadata. It never invents source PTS.
An original decoded prefix may consequently have extra frames; inspect verifier
warnings and the explicit counters. Timing loss inside an established segment
remains an error. All timed frames inside a valid segment retain the existing
native-rate recording path.
