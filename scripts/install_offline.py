"""Restore only this project's .venv from approved hash-locked local wheels."""
import argparse
from pathlib import Path
import subprocess
import sys
import venv

root=Path(__file__).resolve().parents[1]

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install',action='store_true',help='Create/use .venv and install locked local wheels; default is read-only dry-run')
    args=parser.parse_args()
    if sys.version_info[:2]!=(3,13): parser.error('Use 64-bit Python 3.13, matching the Windows wheelhouse')
    if sys.maxsize<2**32: parser.error('64-bit Python is required')
    if not (root/'wheelhouse').is_dir(): parser.error('Copy the approved private wheelhouse here first; nothing will be downloaded')
    python=root/'.venv/Scripts/python.exe'
    if not python.is_file():
        if not args.install: parser.error('.venv is missing; review the instructions and run --install to create it')
        venv.EnvBuilder(with_pip=True).create(root/'.venv')
    command=[str(python),'-m','pip','install','--no-index','--find-links',str(root/'wheelhouse'),
             '--require-hashes','-r',str(root/'requirements.lock')]
    if not args.install: command+=['--dry-run','--ignore-installed']
    subprocess.run(command,cwd=root,check=True)
    if args.install:
        subprocess.run([str(python),'-m','pip','check'],cwd=root,check=True)
        subprocess.run([str(python),str(root/'run.py'),'doctor'],cwd=root,check=True)
