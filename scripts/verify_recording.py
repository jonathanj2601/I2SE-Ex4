from pathlib import Path
import argparse
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from racecar.recording.verify import verify_session

if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Verify local video/CSV frame correspondence; no hardware access')
    parser.add_argument('session',type=Path)
    args=parser.parse_args()
    result=verify_session(args.session)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result['valid'] else 1)
