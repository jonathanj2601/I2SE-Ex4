"""Laps only, with the saved v2 profile and the checks that already passed."""
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))

if __name__=='__main__':
    from racecar.hardware.race_session import FastGuide
    FastGuide(root).run()
