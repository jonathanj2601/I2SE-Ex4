# Offline installation and execution

This guide is for Windows. The steps for macOS and Linux are in the [README](../README.md#install).

Use 64-bit Python 3.13 on Windows. The project was verified with Python 3.13.5.
All approved dependencies are hash-locked in requirements.lock; 26 distributions
are cached in the ignored wheelhouse. No global packages or Apple drivers are needed
for simulation, local analysis and the existing camera connection.

The source checkout runs directly; no editable package install, build backend,
Node, IDE, Codex runtime or external frontend asset is required.

```bat
run.cmd doctor
run.cmd
```

Open http://127.0.0.1:8000. Hardware capabilities are disabled by default.

For a fresh checkout, first copy the approved wheelhouse alongside requirements.lock.
It is intentionally absent from Git. Use the installed Python 3.13 interpreter:

```bat
py -3.13 scripts\install_offline.py --install
```

If the Python launcher is unavailable, replace `py -3.13` with the full path to your
actual Python 3.13 executable. The installer creates/uses only this project's .venv
and invokes pip with --no-index and --require-hashes. It downloads nothing and does
not change execution policy, firewall or system settings. Existing environments are
not deleted. Review package installation before running it on a new machine.

Without the wheelhouse, a computer with internet access can install the same locked
versions from PyPI. This was tested in a fresh clone on the development computer:

```bat
py -3.13 -m venv .venv
.venv\Scripts\python.exe -m pip install --require-hashes -r requirements.lock
run.cmd doctor
```

Read-only wheelhouse availability verification:

```bat
.venv\Scripts\python.exe scripts\install_offline.py
```

This offline resolver dry-run passed for all 26 locked distributions. Imports,
pip check and H.264/HEVC encode/decode tests passed. A fresh clone was installed from the
wheelhouse on the development computer. Another computer was not tried.

```bat
run.cmd analyze --source "path\to\local-video.mp4"
run.cmd simulate --layout all --style all --strategy both
run.cmd calibrate --help
.venv\Scripts\python.exe -m pytest -q
```

Camera/actuator authorization and the exact physical sequence are in FINALS_HE.md.
All CMD launchers call project Python directly and do not depend on PowerShell
execution policy. Stop the previous camera client before opening another one.
