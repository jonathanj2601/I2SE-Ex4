# Offline operation

Double-click run.cmd or run it from CMD; open http://127.0.0.1:8000. Hardware is disabled
by default. Use run.cmd doctor for environment diagnostics. Windows launchers call
project Python directly without PowerShell policy changes. Source execution needs
no package build, Node, IDE, Codex session, cloud service or external asset.

Modes: local replay, closed-loop simulation, explicitly enabled camera-only preview,
and separately authorized physical racing. FINALS_HE.md contains exact hardware
commands, safe preflight, arming and recording instructions. Missing verification
blocks physical operation. Fault clearance and fresh arming are separate actions.

Original/overlay/semantic/overview tabs use a persistent latest-frame MJPEG stream;
status polling is separate. Recording can start/stop without stopping control.
Finalized session artifacts can be downloaded locally from the history table.
Source video and telemetry remain private under recordings/. Every decoded camera
frame is recorded even when the controller skips frames; held evidence is labeled.

For a deliberately selected private USB-network interface, launch dashboard.py with
--host <laptop-interface-IP>. Wildcard/public binding is refused. A private access
code is generated under local/ and shown on the laptop; enter it on the iPhone.
Do not bind the university network accidentally. Actual iPhone USB reachability and
operation with cellular internet unavailable must be tested; neither is assumed.
The app itself makes no internet calls. No bridge, firewall or driver changes are
automatic or authorized by these instructions. If USB does not work, a separately
verified local-network arrangement is still required for smartphone access.

The iPhone can film externally while the laptop operates the race dashboard.
Phone dashboard verification is a separate test and is not replaced by external
filming. Keep a common visible synchronization event in both original recordings.
