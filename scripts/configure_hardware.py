"""Record owner-observed verification privately. Never opens a camera or socket."""
from datetime import datetime,timezone
import argparse
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.hardware.transport import REQUIRED_VERIFICATIONS,ActuatorCalibration


def integer(question,current,minimum,maximum):
    value=input(f'{question} [{current}]: ').strip()
    value=int(value) if value else current
    if not minimum<=value<=maximum: raise ValueError('Value outside verified range')
    return value


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',type=Path,default=root/'local/hardware.json')
    parser.add_argument('--show',action='store_true',help='Readiness only; no prompts or changes')
    args=parser.parse_args()
    profile=json.loads((args.profile if args.profile.exists() else root/'configs/hardware.example.json').read_text(encoding='utf-8-sig'))
    if args.show:
        print(json.dumps({'control_mode':profile.get('control_mode','image'),
            'missing_verifications':[name for name in REQUIRED_VERIFICATIONS if profile.get(name) is not True]},indent=2))
        raise SystemExit(0)
    print('הכלי שומר תצפיות שכבר ביצעת בלבד. הוא אינו מתחבר לרכב ואינו מפעיל מנוע.')
    print('אל תאשר בדיקה שלא בוצעה. Enter משאיר את המצב הקיים; YES מאשר תוצאה שנצפתה, NO מבטל.')
    questions={
        'camera_verified':'התקבל וידאו רציף מהרכב ונבדקו הרזולוציה והקצב?',
        'orientation_verified':'התמונה זקופה, המצלמה מביטה קדימה וסימונים מתקרבים לתחתית כאשר מזיזים את הרכב קדימה?',
        'neutral_verified':'128/128 עצר בפועל את הגלגלים?',
        'steering_verified':'נבדקו כיווני ההיגוי וטווחי הבתים שתזין בהמשך?',
        'throttle_verified':'נבדקו מצערת קדימה, סף התחלת תנועה וטווח הבתים שתזין בהמשך?',
        'emergency_stop_verified':'נבדק STOP בפועל על גלגלים מקובעים ונצפתה עצירה?',
        'watchdog_verified':'נבדקה עצירה עצמאית לפני neutral הגיבוי וגם באובדן קישור?'}
    evidence=profile.get('verification_evidence') or {}
    if isinstance(evidence,str): evidence={'previous':evidence}
    for key,question in questions.items():
        answer=input(f'{question} מצב נוכחי: {profile.get(key,False)} [YES/NO/Enter]: ').strip().upper()
        if answer=='YES':
            note=input('תוצאה אמיתית / נתיב דוח / זמן עצירה שנצפה: ').strip()
            if not note: raise SystemExit('לא נשמר: יש לתעד ראיה אמיתית לאימות.')
            profile[key]=True;evidence[key]={'observed_utc':datetime.now(timezone.utc).isoformat(),'owner_observation':note}
        elif answer=='NO': profile[key]=False
        elif answer: raise SystemExit('Expected YES, NO or Enter; no changes saved')
    calibration=profile.get('actuator_calibration') or {}
    defaults=vars(ActuatorCalibration())
    calibration={**defaults,**calibration}
    print('הזן רק טווחים שנבדקו. ימין/שמאל מתייחסים לתנועה הפיזית, גם אם מספרי הבתים הפוכים.')
    for name,label in [('steering_left','בית היגוי שמאלה'),('steering_center','בית היגוי ישר'),
                       ('steering_right','בית היגוי ימינה'),('throttle_neutral','בית מצערת עצירה'),
                       ('throttle_forward','הבית המרבי קדימה שנבדק')]:
        calibration[name]=integer(label,calibration[name],0,255)
    for side,label in (('left','שמאלה'),('right','ימינה')):
        key=f'steering_deadband_{side}'
        current=calibration['steering_deadband'] if calibration[key] is None else calibration[key]
        calibration[key]=integer(f'אזור מת בהיגוי {label}: הפרש בתים שנמדד',current,0,30)
    calibration['throttle_deadband']=integer('אזור מת במצערת: הפרש בתים שנמדד',calibration['throttle_deadband'],0,30)
    calibration['steering_limit']=float(input(f"מקדם טווח היגוי מאומת 0–1 [{calibration['steering_limit']}]: ") or calibration['steering_limit'])
    calibration['throttle_limit']=float(input(f"מקדם טווח מצערת מאומת 0–1 [{calibration['throttle_limit']}]: ") or calibration['throttle_limit'])
    ActuatorCalibration(**calibration)
    profile['actuator_calibration']=calibration
    profile['control_endpoint']={'host':'172.16.11.1','port':23458}
    profile['control_mode']=profile.get('control_mode','image')
    profile['rotation']=integer('סיבוב מאומת: 0 או 180',profile.get('rotation',0),0,180)
    if profile['rotation'] not in {0,180}: raise SystemExit('Use 0 or 180; no changes saved')
    profile['verification_evidence']=evidence
    args.profile.parent.mkdir(parents=True,exist_ok=True)
    args.profile.write_text(json.dumps(profile,indent=2,ensure_ascii=False),encoding='utf-8')
    missing=[key for key in REQUIRED_VERIFICATIONS if profile.get(key) is not True]
    print('נשמר מקומית:',args.profile)
    print('חסרים:',', '.join(missing) if missing else 'בדיקות הבסיס אושרו על ידך; דרוש אישור ARM נפרד לכל נסיעה.')
