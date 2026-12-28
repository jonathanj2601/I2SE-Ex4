# Camera-only verification

The standalone diagnostic opens only the selected video source. It contains no
motor sender, arming operation, packet encoder or actuator initialization. Importing
the module does not open the source. RTSP requires an explicit `--allow-network`.
The assistant must not run it against physical hardware without authorization.

For the owner, Windows launcher: `scripts\camera_preview.cmd`. PowerShell prompts
for the URL and requires typing `PREVIEW` before connecting. It now calls Python
directly, avoiding PowerShell execution-policy dependence or security-setting changes.
The owner verified rtsp://172.16.11.1/live/ch00_1 on this car. Other camera applications must be closed because
the manufacturer claims a single simultaneous connection.

Manual equivalent:

```powershell
.\.venv\Scripts\python.exe scripts\camera_diagnostic.py --source rtsp://172.16.11.1/live/ch00_1 --allow-network
```

Open `http://127.0.0.1:8765` on the laptop. Ctrl+C or its Stop button ends capture.
Default duration is 0 (continuous); add `--duration 60` for a one-minute test. An
explicit duration appears as stop_reason=duration-limit in the saved report.
Rotation can be
selected with `--rotation 90`, `180` or `270`; orientation is checked visually, not
automatically claimed. The default server binds loopback only. LAN exposure and
firewall changes are separate decisions, unnecessary for the first camera test.

Each run creates a unique ignored `reports/camera_<date>_<id>/` containing a report,
per-frame diagnostic CSV and first-frame PNG. The preview is resized for display;
native resolution is reported separately. This diagnostic CSV is not the final race
telemetry export. Preview frames may be skipped deliberately; decoded-frame counts
and CSV are recorded by the capture worker independently.

Diagnostics distinguish nominal stream FPS, observed arrival FPS and source PTS
timing. Decode/wait and conversion durations do not measure sensor-to-screen latency.
The owner-operated report camera_20261228_034203_69f9aa28 confirmed H.264 at 1280x720,
1491 decoded frames, zero interruptions, approximately 24.997 source-PTS FPS and
60.063 seconds elapsed with status=complete. The old 60-second default caused that
stop. It contradicts the advertised H.265/20-FPS live format for this tested endpoint;
it does not establish every firmware mode. Steering and firmware stopping remain untested.

The original browser polled one JPEG every 250ms, limiting it to at most 4 FPS and
adding repeated request overhead. That alone cannot prove the reported ~1-FPS cause.
It is replaced by one persistent latest-frame MJPEG stream; metrics polling is separate.
The preview uses 640-pixel display width; source resolution and saved first frame stay
native. The report now includes preview HTTP delivery metrics, explicitly not browser
rendering FPS. Local generated-stream testing delivered about 21.6 FPS for a 25-FPS
producer; a physical-browser retest is still required. No new physical connection was
opened by the assistant to obtain these results.

No orientation is inferred from manufacturer claims. A bounded child process
and timeout-based termination prevent a blocked native decoder from hanging the
parent indefinitely. Disconnection produces a report even after a decoding error.

For offline verification, use a local file path without `--allow-network`. No live
source is contacted by the automated tests. The public tests generate their own
H.264 and HEVC fixtures; private references remain ignored.
