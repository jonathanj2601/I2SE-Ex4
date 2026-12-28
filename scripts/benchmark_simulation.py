"""Image-only closed-loop benchmark; evaluation truth is logged after decisions."""
from dataclasses import asdict,fields
from pathlib import Path
import argparse
from datetime import datetime
import json
import hashlib
import sys
import time

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
import cv2
import numpy as np
from racecar.control.predictive import PredictiveController,ControllerConfig
from racecar.perception.vision import RoadPerception
from racecar.perception.overlay import annotate
from racecar.simulation.world import TrackWorld,SimConfig


def trial(config,duration=60,*,strategy='predictive',max_throttle=.4,acceleration_rate=.4):
    world=TrackWorld(config)
    calibrated=strategy!='image'
    vision=RoadPerception(image_to_ground=world.camera_calibration() if calibrated else None)
    controller_config=ControllerConfig(max_throttle=max_throttle,acceleration_rate=acceleration_rate,
                                    speed_strategy='baseline' if strategy=='image' else strategy,max_speed_mps=config.max_speed,
                                    wheelbase_m=config.wheelbase,max_steering_rad=config.max_steering)
    controller=PredictiveController(controller_config,world.camera_calibration() if calibrated else None)
    states=[];commands=[];compute_ms=[];observation_states=[];detection=0;started=time.perf_counter()
    image=world.camera();obs=plan=None
    for i in range(round(duration/.05)):
        cycle=time.perf_counter()
        image=world.camera()
        obs=vision.process(image,i,world.time)
        plan=controller.plan(obs,int((world.time+1)*1e9))
        compute_ms.append((time.perf_counter()-cycle)*1000)
        commands.append((plan.command.steering,plan.command.throttle))
        observation_states.append(obs.state)
        world.step(plan.command.steering,plan.command.throttle,.05)
        states.append(world.evaluation())
        detection+=obs.state=='measured'
    report={'configuration':asdict(config),'duration_s':duration,'wall_time_s':time.perf_counter()-started,
            'controller_configuration':asdict(controller_config),
            'measured_frame_fraction':detection/len(states),'final':states[-1],
            'max_center_error_m':max(s['center_error_m'] for s in states),
            'valid_laps':states[-1]['valid_laps'],'valid_lap_times_s':world.lap_times_s,
            'note':'Synthetic closed-loop evidence only; no physical performance claim.'}
    report['terminal_observation']={f.name:getattr(obs,f.name) for f in fields(obs) if f.name!='semantic'}
    controls=np.asarray(commands)
    changes=np.diff(controls[:,0])
    report['performance']={'average_speed_mps':float(np.mean([s['speed_m_s'] for s in states])),
        'maximum_speed_mps':max(s['speed_m_s'] for s in states),
        'compute_p50_ms':float(np.percentile(compute_ms,50)),
        'compute_p95_ms':float(np.percentile(compute_ms,95)),
        'steering_total_variation':float(np.abs(changes).sum()),
        'steering_rate_rms_per_s':float(np.sqrt(np.mean((changes/.05)**2))) if len(changes) else 0,
        'automatic_stop_episodes':int(sum(b==0 and a>0 for a,b in zip(controls[:-1,1],controls[1:,1]))),
        'human_interventions':0,'observation_counts':{name:observation_states.count(name) for name in set(observation_states)},
        'latency_note':'Camera/render+vision+control wall computation; configured camera/command delays are separate. Not physical end-to-end latency.'}
    report['lap_crossings_s']=[state['time_s'] for i,state in enumerate(states)
                              if state['laps']>(states[i-1]['laps'] if i else 0)]
    report['code_sha256']={name:hashlib.sha256((root/path).read_bytes()).hexdigest() for name,path in
        [('vision','src/racecar/perception/vision.py'),('control','src/racecar/control/predictive.py'),
         ('simulation','src/racecar/simulation/world.py')]}
    return report,annotate(image,obs,plan,time_s=world.time,frame_id=len(states)-1),world.overview()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--duration',type=float,default=60)
    parser.add_argument('--layout',default='oval',choices=['oval','hairpin','serpentine','all'])
    parser.add_argument('--style',default='white',choices=['white','pink','dark','all'])
    parser.add_argument('--strategy',default='predictive',choices=['baseline','predictive','image','both'])
    parser.add_argument('--max-throttle',type=float,default=.4)
    parser.add_argument('--acceleration-rate',type=float,default=.4)
    parser.add_argument('--wheelbase',type=float,default=.08)
    parser.add_argument('--max-steering',type=float,default=.48)
    parser.add_argument('--seed',type=int,default=1)
    parser.add_argument('--stress',action='store_true',help='Add original arrows, checks, crease shadows and illumination gradient')
    args=parser.parse_args()
    output=root/'reports'/'simulation'/datetime.now().strftime('%Y%m%d_%H%M%S');output.mkdir(parents=True,exist_ok=False)
    reports=[]
    for layout in ['oval','hairpin','serpentine'] if args.layout=='all' else [args.layout]:
        for style in ['white','pink','dark'] if args.style=='all' else [args.style]:
            for strategy in ['baseline','predictive'] if args.strategy=='both' else [args.strategy]:
                report,fpv,overview=trial(SimConfig(layout=layout,style=style,seed=args.seed,
                    wheelbase=args.wheelbase,max_steering=args.max_steering,stress=args.stress),args.duration,
                                        strategy=strategy,max_throttle=args.max_throttle,acceleration_rate=args.acceleration_rate)
                reports.append(report)
                cv2.imwrite(str(output/f'{layout}_{style}_{strategy}_fpv.jpg'),fpv)
                cv2.imwrite(str(output/f'{layout}_{style}_{strategy}_overview.jpg'),overview)
                (output/'results.json').write_text(json.dumps(reports,indent=2))
                print(json.dumps(report),flush=True)
