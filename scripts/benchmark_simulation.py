"""Image-only closed-loop benchmark; evaluation truth is logged after decisions."""
from dataclasses import asdict
from pathlib import Path
import argparse
from datetime import datetime
import json
import sys
import time

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
import cv2
from racecar.control.predictive import PredictiveController,ControllerConfig
from racecar.perception.vision import RoadPerception
from racecar.perception.overlay import annotate
from racecar.simulation.world import TrackWorld,SimConfig


def trial(config,duration=60):
    world=TrackWorld(config)
    vision=RoadPerception()
    controller=PredictiveController(ControllerConfig(max_throttle=.40,
                                    wheelbase_m=config.wheelbase,max_steering_rad=config.max_steering),world.camera_calibration())
    states=[];detection=0;started=time.perf_counter()
    image=world.camera();obs=plan=None
    for i in range(round(duration/.05)):
        image=world.camera()
        obs=vision.process(image,i,world.time)
        plan=controller.plan(obs,int((world.time+1)*1e9))
        world.step(plan.command.steering,plan.command.throttle,.05)
        states.append(world.evaluation())
        detection+=obs.state=='measured'
    report={'configuration':asdict(config),'duration_s':duration,'wall_time_s':time.perf_counter()-started,
            'measured_frame_fraction':detection/len(states),'final':states[-1],
            'max_center_error_m':max(s['center_error_m'] for s in states),
            'valid_laps':states[-1]['laps'] if states[-1]['off_track_events']==0 else 0,
            'note':'Synthetic closed-loop evidence only; no physical performance claim.'}
    report['lap_crossings_s']=[state['time_s'] for i,state in enumerate(states)
                              if state['laps']>(states[i-1]['laps'] if i else 0)]
    return report,annotate(image,obs,plan,time_s=world.time,frame_id=len(states)-1),world.overview()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--duration',type=float,default=60)
    parser.add_argument('--layout',default='oval',choices=['oval','hairpin','serpentine','all'])
    parser.add_argument('--style',default='white',choices=['white','pink','dark','all'])
    args=parser.parse_args()
    output=root/'reports'/'simulation'/datetime.now().strftime('%Y%m%d_%H%M%S');output.mkdir(parents=True,exist_ok=False)
    reports=[]
    for layout in ['oval','hairpin','serpentine'] if args.layout=='all' else [args.layout]:
        for style in ['white','pink','dark'] if args.style=='all' else [args.style]:
            report,fpv,overview=trial(SimConfig(layout=layout,style=style),args.duration)
            reports.append(report)
            cv2.imwrite(str(output/f'{layout}_{style}_fpv.jpg'),fpv)
            cv2.imwrite(str(output/f'{layout}_{style}_overview.jpg'),overview)
            (output/'results.json').write_text(json.dumps(reports,indent=2))
            print(json.dumps(report),flush=True)
