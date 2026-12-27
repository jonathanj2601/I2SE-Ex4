# Local installation and offline operation

Use the installed 64-bit Python 3.13.5 at:
`C:\Users\jonat\AppData\Local\Programs\Python\Python313\python.exe`.
Do not reuse an environment from another university project. The project `.venv`
has been created; third-party installation requires the owner's separate approval.

| Direct dependency | Version | Purpose |
|---|---|---|
| numpy | 2.5.5 | Image arrays, geometry, simulation |
| opencv-python-headless | 5.1.0.95 | Perception, calibration, drawing and image encoding |
| av | 19.1.0 | FFmpeg-backed demux/decode/encode and media timestamps |
| fastapi | 0.169.0 | Local API and static dashboard |
| uvicorn | 0.58.0 | ASGI server without optional cloud or reload extras |
| pytest | 9.2.0 | Automated tests |
| httpx | 0.29.0 | Local API tests |

These versions and Windows wheel metadata were inspected on PyPI. Installation,
codec capability and offline recovery are separate verification steps. Resolved
transitive versions and wheel hashes will be recorded in `requirements.lock`.

After approval, download binary wheels into ignored `wheelhouse/`, generate a
hash-pinned lock, and install into `.venv` from those local files. No global packages,
Apple drivers or network settings are changed by Python dependency setup.

```powershell
.\.venv\Scripts\python.exe run.py doctor
.\.venv\Scripts\python.exe scripts\test_foundation.py
```

`scripts\doctor.cmd` also runs from Windows Explorer. The current doctor is read-only
and does not connect to hardware. Source-checkout execution does not require an
editable package installation or a build backend.

Before physical camera use, verify a local H.264 file, available HEVC decoding and
actual decoded HEVC test material. Decoder enumeration alone is not a hardware test.
Then verify the real live stream after explicit user authorization. Offline launch
must also be retested after a complete Windows restart.
