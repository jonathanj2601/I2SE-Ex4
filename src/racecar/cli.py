"""Explicit commands; startup and environment inspection never contact a car."""
import argparse
from importlib import metadata, util
import json
from pathlib import Path
import platform
import sys
import runpy

from . import __version__

RUNTIME_MODULES = {
    "numpy": "numpy",
    "opencv-python-headless": "cv2",
    "av": "av",
    "fastapi": "fastapi",
    "uvicorn": "uvicorn",
}


def environment_report() -> dict:
    packages = {}
    for package, module in RUNTIME_MODULES.items():
        available = util.find_spec(module) is not None
        try:
            version = metadata.version(package)
        except metadata.PackageNotFoundError:
            version = None
        packages[package] = {"available": available, "version": version}
    return {
        "application_version": __version__,
        "python": platform.python_version(),
        "executable": sys.executable,
        "project_root": str(Path(__file__).resolve().parents[2]),
        "in_virtual_environment": sys.prefix != sys.base_prefix,
        "dependencies": packages,
        "dependencies_available": all(p["available"] for p in packages.values()),
        "hardware_verified": False,
        "safety_state": "disarmed",
    }


def main(argv: list[str] | None = None) -> int:
    argv=list(sys.argv[1:] if argv is None else argv)
    entrypoints={'dashboard':'dashboard.py','camera':'camera_preview.py','analyze':'analyze_video.py',
                 'simulate':'benchmark_simulation.py','verify-recording':'verify_recording.py',
                 'calibrate':'calibrate_camera.py'}
    if not argv: argv=['dashboard']
    if argv[0] in entrypoints:
        script=Path(__file__).resolve().parents[2]/'scripts'/entrypoints[argv[0]]
        previous=sys.argv
        try:
            sys.argv=[str(script),*argv[1:]]
            runpy.run_path(str(script),run_name='__main__')
        finally: sys.argv=previous
        return 0
    parser = argparse.ArgumentParser(description="Amazing Race offline RC toolkit")
    parser.add_argument("--version", action="version", version=__version__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("doctor", help="Inspect the local environment without network I/O")
    for command in entrypoints:
        sub.add_parser(command,help='Run the '+command+' tool (append --help for its options)')
    args = parser.parse_args(argv)
    if args.command == "doctor":
        report = environment_report()
        print(json.dumps(report, indent=2))
        return 0 if report["dependencies_available"] else 2
    return 2
