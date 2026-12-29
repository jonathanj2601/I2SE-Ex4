"""Find how far the steering really turns: raised wheels, neutral motor, one step at a time.

Each step shows the previous byte and then the new one, so the operator can see
whether the wheels move farther. The first step that does not, or any buzzing,
strain or heat, ends the side; the step before it is the verified limit.
"""
import json
from pathlib import Path
import time

from .probe import STEERING_STEPS,ProbePlan,run_probe

ANSWERS={'FARTHER','SAME','PROBLEM'}


def step_side(side,report,*,confirm,observe,probe):
    """Run one side until it stops turning farther and store the verified limit.

    `confirm(byte)` must be true before anything is sent, `observe(byte)` returns
    what the operator saw and `probe(plan)` sends one bounded step.
    """
    steps=STEERING_STEPS[side];limit=steps[0];seen=[];ended='all-steps-turned-farther'
    for previous,byte in zip(steps,steps[1:]):
        if not confirm(byte): ended='operator-ended';break
        result=probe(ProbePlan(byte,128,.8,0.,previous))
        if result.get('error'): ended='send-error: '+result['error'];break
        answer=observe(byte)
        if answer not in ANSWERS: answer='PROBLEM'  # Unclear is never a pass.
        seen.append({'byte':byte,'seen':answer})
        if answer!='FARTHER': ended='no-extra-angle' if answer=='SAME' else 'buzzing-strain-or-heat';break
        limit=byte
    result={'side':side,'verified_limit':limit,'steps':seen,'ended':ended,'finished_unix_s':time.time(),
            'note':'Wheel angle in the air, as seen by the operator. The radius is measured on the floor.'}
    report=Path(report);report.parent.mkdir(parents=True,exist_ok=True)
    report.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result


def verified_limit(folder,side):
    """Limit of the newest check of this side; the bench range without one."""
    found=[]
    for path in Path(folder).glob(f'*_{side}.json'):
        try: result=json.loads(path.read_text(encoding='utf-8'))
        except (OSError,ValueError): continue
        if result.get('side')==side and result.get('verified_limit') in STEERING_STEPS[side]: found.append(result)
    return max(found,key=lambda r:r['finished_unix_s'])['verified_limit'] if found else STEERING_STEPS[side][0]


def side_of(byte): return 'right' if byte>128 else 'left'


def allowed(folder,byte):
    """A byte outside 96-160 is allowed only up to the verified limit of its side."""
    side=side_of(byte)
    return byte in STEERING_STEPS[side] and STEERING_STEPS[side].index(byte)<=STEERING_STEPS[side].index(verified_limit(folder,side))
