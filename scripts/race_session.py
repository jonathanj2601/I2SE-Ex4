"""Guided physical session: checks, steering limits, v2 profile, laps, throttle steps."""
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))

if __name__=='__main__':
    from racecar.hardware.race_session import Guide
    Guide(root).run()
