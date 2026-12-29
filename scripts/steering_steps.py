"""Operator-run steering range check: wheels raised, motor neutral. Dry run by default."""
from datetime import datetime
import argparse
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.probe import STEERING_STEPS,run_probe
from racecar.hardware.steering_steps import step_side

ACK='WHEELS SECURED; SWITCH READY'

if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Approved steering steps with raised wheels. Without --execute nothing is sent.')
    parser.add_argument('side',choices=sorted(STEERING_STEPS))
    parser.add_argument('--host',default='172.16.11.1')
    parser.add_argument('--port',type=int,default=23458)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args();steps=STEERING_STEPS[args.side]
    print('Steps:',' -> '.join(str(b) for b in steps),'| motor byte always 128 | 0.8 s per byte')
    if not args.execute:
        print('Dry run: nothing was sent. Add --execute only beside the car.')
        raise SystemExit(0)
    print('גלגלים באוויר, הרכב מקובע, יד ליד המתג. המנוע לא מופעל. בכל שלב רואים קודם את הבית הקודם ואז את החדש.')
    if input(f'הקלד {ACK}: ').strip()!=ACK: raise SystemExit('Cancelled; no connection opened')
    if input('רק אחרי בדיקת neutral מוצלחת, הקלד NEUTRAL VERIFIED: ').strip()!='NEUTRAL VERIFIED':
        raise SystemExit('Cancelled; no connection opened')
    folder=root/'reports/steering_steps';stamp=f'{datetime.now():%Y%m%d_%H%M%S}'

    def confirm(byte):
        extra=' (מעבר לטווח בקוד הקורס; עצור בכל זמזום)' if byte>192 else ''
        return input(f'\nהשלב הבא: {byte}{extra}. הקלד {byte} כדי לשלוח, או Enter לסיום: ').strip()==str(byte)

    def observe(byte):
        print('FARTHER = הגלגלים פנו עוד | SAME = אין תוספת | PROBLEM = זמזום, מאמץ, חום או ריח')
        return input(f'מה ראית ב־{byte}? ').strip().upper()

    def probe(plan):
        return run_probe(plan,folder/'sent'/f'{stamp}_{plan.wheel}.json',endpoint=(args.host,args.port),
                         authorized=True,secured_ack=ACK)

    result=step_side(args.side,folder/f'{stamp}_{args.side}.json',confirm=confirm,observe=observe,probe=probe)
    print('Verified limit:',args.side,result['verified_limit'],'| ended:',result['ended'])
