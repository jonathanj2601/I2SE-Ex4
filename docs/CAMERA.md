# Camera-only verification

The standalone diagnostic opens only the selected video source. It contains no
motor sender, arming operation, packet encoder or actuator initialization. Importing
the module does not open the source. RTSP requires an explicit `--allow-network`.
The assistant must not run it against physical hardware without authorization.

For the owner, Windows launcher: `scripts\camera_preview.cmd`. PowerShell prompts
for the URL and requires typing `PREVIEW` before connecting. The starter URL is only
an unverified candidate. Existing camera applications must be closed first because
the manufacturer claims a single simultaneous connection.

Manual equivalent:

```powershell
.\.venv\Scripts\python.exe scripts\camera_diagnostic.py --source rtsp://172.16.11.1/live/ch00_1 --allow-network --duration 60
```

Open `http://127.0.0.1:8765` on the laptop. Ctrl+C stops capture. Rotation can be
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
No FPS or orientation is inferred from manufacturer claims. A bounded child process
and timeout-based termination prevent a blocked native decoder from hanging the
parent indefinitely. Disconnection produces a report even after a decoding error.

For offline verification, use a local file path without `--allow-network`. No live
source is contacted by the automated tests. The public tests generate their own
H.264 and HEVC fixtures; private references remain ignored.
