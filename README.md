# The Amazing Race — Autonomous FPV RC Racing

An Introduction to Software Engineering project at Ariel University. The goal is
to complete as many valid autonomous laps as possible in one minute, with at least
one full lap in **under 60 seconds**, without crossing the road's outer boundaries.
Following the dashed center marking is permitted.

The system targets an ordinary Windows 11 laptop, CPU processing and offline
operation. The reported vehicle is a TELECAR FPV CAR 6401. Manufacturer claims and
starter protocol values remain unverified on this particular vehicle.

## Current status

Development has started. The foundation includes shared command/timestamp contracts,
an environment diagnostic, dependency declarations, tests and engineering documents.
The offline environment and timestamp-preserving video reader are locally verified.
A standalone camera-only diagnostic is implemented in the working tree and is
proposed as a separate milestone commit; see [camera instructions](docs/CAMERA.md).
Perception, autonomous control, simulation, recording and the mobile dashboard
remain **under development**, not validated capabilities yet.
No physical camera connection, motor test or autonomous race has been performed.

## Intended operation

1. Analyze recorded FPV video with centerline, control and semantic overlays.
2. Run a genuinely closed-loop FPV simulator through the same perception/controller.
3. Preview and diagnose the physical camera without a motor-control sender.
4. Deliberately arm and run physical autonomous races after hardware verification.

The planned perception adapts to light, pink and dark surfaces and both marking
polarities. It uses local contrast, continuous boundaries, dashed center geometry
and temporal consistency. Road and non-road areas may have the same surface color.
The controller receives geometric observations and uncertainty, never a simulator
map, vehicle ground truth or a hardcoded sequence of turns.

## Local environment check

The project uses a dedicated `.venv` based on the user's installed Python 3.13.
From the project root, run:

```powershell
.\.venv\Scripts\python.exe run.py doctor
.\.venv\Scripts\python.exe scripts\test_foundation.py
```

The doctor reports missing dependencies with exit code 2. It does not open a camera,
create an actuator sender or contact a vehicle. See [installation](docs/INSTALLATION.md)
before installing dependencies. No temporary assistant runtime is required.

## Architecture and documentation

Single timestamped video ingest → perception/uncertainty → local path and speed
planning → shared controller → independent safety supervisor → selected actuator.
Recording and the web dashboard must not block the control loop.

- [Requirements and acceptance criteria](docs/SRS.md)
- [Architecture and safety boundaries](docs/ARCHITECTURE.md)
- [Dependencies and offline setup](docs/INSTALLATION.md)
- [Validation strategy and current results](docs/TESTING.md)
- [Implementation progress and traceability](docs/TRACEABILITY.md)
- [AI usage](AI_USAGE.md) and [third-party acknowledgements](THIRD_PARTY_NOTICES.md)

## Safety and evidence

Physical operation must default to DISARMED, require deliberate arming, expire
stale commands and latch faults. Software cannot guarantee stopping after complete
communication loss unless the vehicle firmware provides a verified watchdog.
The vehicle's underside power switch is the reported physical cutoff; accessibility
and actual stopping behavior still require a controlled test.

Required race evidence is an unmodified source recording, synchronized overlay and
CSV with `time,frame,wheel,speed`. Camera FPS, recording FPS and command frequency
are separate quantities. Original PTS and additional diagnostics will be preserved.

## Repository privacy and development history

The entire private `reference/` directory, `.venv`, credentials, local hardware
profiles, wheelhouse and generated recordings are ignored. Public fixtures will be
procedurally generated; private photos/videos are not redistributed. Technical
documents summarize independently established requirements without embedding the
raw assignment or reference media.

Each functional milestone has tests and documentation. Staging/committing requires
the owner's explicit approval after reviewing the exact file list; every push
requires separate approval. No physical results or development history are fabricated.
