"""Run the local source checkout without installing it or accessing a network."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from racecar.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
