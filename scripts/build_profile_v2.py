"""Build or step local/hardware-working-car-v2.json from physical measurements. No network.

  build_profile_v2.py                                   build from the raised steering steps, limit 144
  build_profile_v2.py --phone                           the same, corrected by phone measurements
  build_profile_v2.py --throttle 152 --clean-lap NAME   one step up after a clean lap at the current limit
  build_profile_v2.py --throttle 144                    back down
"""
import argparse
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.profile_v2 import build,change_throttle,save

ORIGINAL=root/'local/hardware-working-car.json'
TARGET=root/'local/hardware-working-car-v2.json'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--throttle',type=int,help='new throttle limit of the existing v2 profile')
    parser.add_argument('--clean-lap',help='recording of a clean lap at the current limit')
    parser.add_argument('--phone',action='store_true',help='use reports/phone/results/measurements.json')
    args=parser.parse_args()
    try:
        if args.throttle is None:
            measured=json.loads((root/'reports/phone/results/measurements.json').read_text(encoding='utf-8')) if args.phone else None
            profile=build(json.loads(ORIGINAL.read_text(encoding='utf-8-sig')),root/'reports/steering_steps',measured)
        else:
            session=root/'recordings'/Path(args.clean_lap).name if args.clean_lap else None
            profile=change_throttle(json.loads(TARGET.read_text(encoding='utf-8')),args.throttle,root/'reports/floor_runs',session)
        actuator,response=profile['actuator_calibration'],profile['steering_response']
        print(f"Steering: left {actuator['steering_left']}, straight {actuator['steering_center']}, right {actuator['steering_right']}")
        for name,byte in (('left',actuator['steering_left']),('right',actuator['steering_right'])):
            print(f"  expected {name} radius: {1/abs(response['curvature_per_byte']*(byte-response['straight_byte'])):.0f} cm")
        print('Throttle limit:',actuator['throttle_forward'])
        if args.throttle is None: question,word='Type I MEASURED THIS if these limits match what you saw: ','I MEASURED THIS'
        elif args.clean_lap: question,word='Full lap, and the whole car stayed between the lines? Type CLEAN LAP: ','CLEAN LAP'
        else: question=word=None
        if word and input(question).strip()!=word: raise SystemExit('Nothing was saved')
        save(profile,TARGET)
    except (OSError,ValueError,KeyError,PermissionError) as error: raise SystemExit(f'Nothing was saved: {error}')
    print('Saved:',TARGET.relative_to(root))
