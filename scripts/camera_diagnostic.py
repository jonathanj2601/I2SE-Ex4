"""Manually invoked camera-only entry point. Importing it does not open a source."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from racecar.acquisition.camera import main

if __name__ == "__main__":
    raise SystemExit(main())
