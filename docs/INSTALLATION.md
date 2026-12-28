# Local installation and offline operation

Use the installed 64-bit Python 3.13.5 at:
`C:\Users\jonat\AppData\Local\Programs\Python\Python313\python.exe`.
Do not reuse an environment from another university project. The project `.venv`
has been created. The owner approved installation; all 26 resolved distributions
were installed from the local wheelhouse using the hash-pinned requirements.lock.

| Direct dependency | Version | Purpose |
|---|---|---|
| numpy | 2.5.5 | Image arrays, geometry, simulation |
| opencv-python-headless | 5.1.0.95 | Perception, calibration, drawing and image encoding |
| av | 19.1.0 | FFmpeg-backed demux/decode/encode and media timestamps |
| fastapi | 0.169.0 | Local API and static dashboard |
| uvicorn | 0.58.0 | ASGI server without optional cloud or reload extras |
| pytest | 9.2.0 | Automated tests |
| httpx | 0.29.0 | Local API tests |

Imports and pip check passed. Actual synthetic H.264 and HEVC encode/decode tests
passed, and all eleven private reference videos were decoded sequentially. These
results do not verify the physical camera's stream. An offline resolver dry run
with --ignore-installed also found every locked dependency locally. A complete
Windows restart and actual clean-environment recovery remain pending.

To restore the approved environment from the existing ignored wheelhouse:

```powershell
.\.venv\Scripts\python.exe -m pip install --no-index --find-links=wheelhouse --require-hashes -r requirements.lock
```

No global packages, Apple drivers or network settings were changed by setup.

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
