"""Operator-run floor measurement of turning radius and speed. Dry-run by default."""
from datetime import datetime
import argparse
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.floor_run import FLOOR_ACK,FloorPlan,normalized,run_floor
from racecar.hardware.transport import load_verified_profile


def key_pressed():
    import msvcrt
    return bool(msvcrt.kbhit())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='One short fixed-byte floor run. Without --execute nothing is sent.')
    parser.add_argument('--profile',type=Path,default=root/'local/hardware-working-car.json')
    parser.add_argument('--wheel',type=int,default=128,help='96 (full left) to 160 (full right)')
    parser.add_argument('--throttle',type=int,default=140,help='128 to 144')
    parser.add_argument('--seconds',type=float,default=1.,help='motor time, up to 4 seconds')
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    try:
        plan=FloorPlan(args.wheel,args.throttle,args.seconds)
        _,calibration,_=load_verified_profile(args.profile)
        steering,throttle=normalized(plan,calibration)
    except (OSError,ValueError,PermissionError) as exc: parser.error(str(exc))
    print(json.dumps({'dry_run':not args.execute,**vars(plan),'steering':round(steering,3),
                      'throttle_request':round(throttle,3)}))
    if not args.execute:
        print('Dry run: nothing was sent. Add --execute only beside the car.')
        raise SystemExit(0)
    print('נסיעה עיוורת קצרה על הרצפה. פנה שטח, החזק יד ליד המתג. כל מקש עוצר.')
    if input(f'הקלד {FLOOR_ACK}: ').strip()!=FLOOR_ACK: raise SystemExit('Cancelled; no connection opened')
    if input('הקלד ARM REAL CAR: ').strip()!='ARM REAL CAR': raise SystemExit('Cancelled; no connection opened')
    report=root/'reports/floor_runs'/f"{datetime.now():%Y%m%d_%H%M%S}_w{plan.wheel}_t{plan.throttle}.json"
    result=run_floor(plan,report,profile=args.profile,floor_ack=FLOOR_ACK,arm_ack='ARM REAL CAR',stop_requested=key_pressed)
    print('Result:',result['outcome'],'| motor command seconds:',result['motor_command_s'],'|',report)
    raise SystemExit(0 if result['outcome']=='completed' else 1)
