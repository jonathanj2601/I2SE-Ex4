from datetime import datetime
import argparse
import json
from pathlib import Path
import sys
import uuid

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.probe import ProbePlan,run_probe
from racecar.hardware.protocol import build_packet

if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Secured-wheel calibration probe. Dry-run by default; never use on the floor.')
    parser.add_argument('phase',choices=['neutral','steering','throttle','watchdog'])
    parser.add_argument('--host',default='172.16.11.1')
    parser.add_argument('--port',type=int,default=23458)
    parser.add_argument('--wheel',type=int,default=128)
    parser.add_argument('--throttle',type=int,default=128)
    parser.add_argument('--duration',type=float,default=.20)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if args.phase=='neutral' and (args.wheel!=128 or args.throttle!=128): parser.error('Neutral must remain 128/128')
    if args.phase=='steering' and args.throttle!=128: parser.error('Steering probes must keep neutral throttle')
    if args.phase in {'throttle','watchdog'} and args.wheel!=128: parser.error('Throttle probes must keep steering centered')
    plan=ProbePlan(args.wheel,args.throttle,args.duration,.5 if args.phase=='watchdog' else 0)
    if not args.execute:
        print(json.dumps({'dry_run':True,'plan':vars(plan),'packet':build_packet(plan.wheel,plan.throttle).hex(),
                          'network_opened':False},indent=2))
        raise SystemExit(0)
    print('בדיקה על גלגלים מורמים ומקובעים בלבד. ערכי neutral עדיין דורשים אימות. המתג חייב להיות נגיש.')
    if input('הקלד WHEELS SECURED; SWITCH READY לאישור נוכחותך והבדיקה: ').strip()!='WHEELS SECURED; SWITCH READY':
        raise SystemExit('Cancelled; no connection opened')
    if args.phase!='neutral' and input('רק לאחר בדיקת neutral מוצלחת: הקלד NEUTRAL VERIFIED: ').strip()!='NEUTRAL VERIFIED':
        raise SystemExit('Cancelled; no connection opened')
    if args.phase=='watchdog': print('אחרי הפולס לא יישלחו פקודות במשך חצי שנייה. צפה בגלגלים; אם אינם נעצרים, כבה מיד במתג.')
    report=root/'reports/hardware_probes'/(datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]+'.json')
    result=run_probe(plan,report,endpoint=(args.host,args.port),authorized=True,secured_ack='WHEELS SECURED; SWITCH READY')
    print('Report:',report)
    print('שידור אינו הוכחה לעצירה. אמת פיזית ורשום את התוצאה לפני נהיגה.')
    raise SystemExit(1 if result['error'] else 0)
