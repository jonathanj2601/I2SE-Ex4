"""Operator-run floor measurement of turning radius and speed. Dry-run by default."""
from datetime import datetime
import argparse
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.floor_run import (FLOOR_ACK,RAISED_ACK,FloorPlan,confirm_raised_stop,
                                        missing_step_evidence,normalized,opened,run_floor)
from racecar.hardware.transport import load_verified_profile


def key_pressed():
    import msvcrt
    return bool(msvcrt.kbhit())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='One short fixed-byte floor run. Without --execute nothing is sent.')
    parser.add_argument('--profile',type=Path,default=root/'local/hardware-working-car.json')
    parser.add_argument('--wheel',type=int,default=128,help='96 (left) to 160 (right); farther only with --wide-steering')
    parser.add_argument('--throttle',type=int,default=140,help='128 to 144; higher only with --above-144')
    parser.add_argument('--seconds',type=float,default=1.,help='motor time, up to 4 seconds')
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--above-144',action='store_true',help='opt in to one approved step, at most 1 second: 152 or 160, or up to 192 with --raised-stop-check')
    parser.add_argument('--wide-steering',action='store_true',help='opt in to a steering step verified by steering_steps')
    parser.add_argument('--raised-stop-check',action='store_true',help='wheels off the floor; STOP is sent halfway through')
    args=parser.parse_args()
    folder=root/'reports/floor_runs'
    try:
        plan=FloorPlan(args.wheel,args.throttle,args.seconds,args.above_144,args.wide_steering)
        _,calibration,_=load_verified_profile(args.profile)
        steering,throttle=normalized(plan,opened(plan,calibration))
    except (OSError,ValueError,PermissionError) as exc: parser.error(str(exc))
    missing='' if args.raised_stop_check else missing_step_evidence(plan,folder)
    print(json.dumps({'dry_run':not args.execute,**vars(plan),'raised_stop_check':args.raised_stop_check,
                      'steering':round(steering,3),'throttle_request':round(throttle,3)}))
    if missing: print('Not allowed yet:',missing)
    if not args.execute:
        print('Dry run: nothing was sent. Add --execute only beside the car.')
        raise SystemExit(0)
    if missing: raise SystemExit(1)
    if args.raised_stop_check: print('בדיקת STOP: הגלגלים באוויר, הרכב מקובע, יד ליד המתג. STOP נשלח אוטומטית באמצע.')
    else: print('נסיעה עיוורת קצרה על הקנבס. פנה שטח, החזק יד ליד המתג. כל מקש עוצר.')
    ack=RAISED_ACK if args.raised_stop_check else FLOOR_ACK
    if input(f'הקלד {ack}: ').strip()!=ack: raise SystemExit('Cancelled; no connection opened')
    if input('הקלד ARM REAL CAR: ').strip()!='ARM REAL CAR': raise SystemExit('Cancelled; no connection opened')
    kind='raised_' if args.raised_stop_check else ''
    report=folder/f"{datetime.now():%Y%m%d_%H%M%S}_{kind}w{plan.wheel}_t{plan.throttle}.json"
    result=run_floor(plan,report,profile=args.profile,floor_ack=ack,arm_ack='ARM REAL CAR',
                     stop_requested=key_pressed,raised_stop_check=args.raised_stop_check)
    print('Result:',result['outcome'],'| motor command seconds:',result['motor_command_s'],'|',report)
    if args.raised_stop_check:
        answer=input('הגלגלים הסתובבו ואז נעצרו מיד? הקלד STOPPED רק אם ראית זאת: ').strip()
        passed=confirm_raised_stop(report,answer=='STOPPED')
        print('STOP check passed' if passed else 'STOP check NOT passed: do not drive this step')
        raise SystemExit(0 if passed else 1)
    raise SystemExit(0 if result['outcome']=='completed' else 1)
