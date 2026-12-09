"""Search 100 measured candidates for each task-book navigation fault."""
import argparse
import csv
import json
from pathlib import Path

from evaluate import BASE
from simulator import ROOT, Simulator

ROUNDS=100


def f(kind,step=1,**kwargs):
    return dict(type=kind,step=step,**kwargs)


def c(change,event,terminal=None,contact=0):
    return (change,event,terminal,contact)


def profiles():
    narrow=dict(map=['########','#......#','########'],start=[1,1],nav_goals=[[6,1]],
                destination=[6,1],robot={'radius_m':.49},
                connectivity=8,shortcut_paths=True)
    goal=[[6,4]]
    yield 'kidnap',[
        c(dict(faults=[f('kidnap',position=[9,3])]),{'action':'scan_match_relocalization'}),
        c(dict(faults=[f('kidnap',position=[9,3])],scan_noise_cells=1,seed=42),{'event':'localization_mismatch'}),
    ]
    yield 'lidar_dropout',[
        c(dict(faults=[f('lidar_dropout',duration=duration)]),{'action':'wait_for_fresh_scan'})
        for duration in (1,2)
    ]
    yield 'lidar_blackout',[
        c(dict(faults=[f('lidar_blackout',step=step)]),{'event':'safe_stop'},'lidar_blackout')
        for step in (1,3)
    ]
    yield 'odom_drift',[
        c(dict(faults=[f('odom_drift',rate=rate,duration=3)]),{'failure':'odom_drift','action':'scan_match_relocalization'})
        for rate in (.4,.8)
    ]
    yield 'tf',[
        c(dict(faults=[f(kind,duration=duration)]),
          {'action':'wait_for_valid_transform'} if kind!='tf_interrupt' else {'event':'safe_stop'},
          'tf_interrupt' if kind=='tf_interrupt' else None)
        for kind,duration in [('tf_delay',1),('tf_jump',2),('tf_interrupt',2)]
    ]
    yield 'particle_degeneracy',[
        c(dict(particle_localizer=True,faults=[f('particle_degeneracy',dominance=weight)]),
          {'event':'particles_reseeded'}) for weight in (.40,.70,.97)
    ]
    yield 'pedestrian',[
        c(dict(faults=[f('pedestrian',position=start,velocity=[-1,0],duration=duration)]),
          {'event':'pedestrian_detected'})
        for start,duration in [([4,1],3),([5,1],3)]
    ]
    yield 'path_blocked',[
        c(dict(nav_goals=[[3,2]],faults=[f('path_blocked',position=cell)]),{'action':'replan'})
        for cell in ([1,2],[2,2])
    ]
    yield 'costmap_pollution',[
        c(dict(faults=[f('costmap_pollution',position=cell)]),{'event':'costmap_cleaned'})
        for cell in ([1,2],[2,2])
    ]
    yield 'narrow_passage',[
        c(narrow,{'reason':'narrow_passage'},'narrow_passage'),
        c(dict(narrow,map=['########','#......#','#......#','########']),
          {'event':'task_finished'}),
    ]
    yield 'unreachable',[
        c(dict(nav_goals=[point],destination=[12,6]),{'event':'goal_diagnostic'},'unreachable')
        for point in ([0,0],[99,0])
    ]
    yield 'contact',[
        c(dict(faults=[f('path_blocked',position=[1,1])]),{'event':'safe_stop'},'obstacle_contact',1),
        c(dict(faults=[f('pedestrian',position=[1,1],duration=3)]),{'event':'safe_stop'},'pedestrian_contact',1),
    ]


def parameters(profile,index):
    q=index/(ROUNDS-1)
    reverse=(index*37%ROUNDS)/(ROUNDS-1)
    if profile in ('kidnap','odom_drift'):
        return dict(scan_match_limit=round(.05+q*.95,4),
                    scan_match_separation=round(.125+reverse*.50,4))
    if profile in ('lidar_dropout','lidar_blackout'):
        return dict(lidar_stop_after=round(2+q*2,4),lidar_resume_frames=round(1+reverse*2,4))
    if profile=='tf':
        return dict(tf_max_age=round(.5+q*1.5,4),tf_jump_limit=round(1.5+reverse*1.5,4))
    if profile=='particle_degeneracy':
        return dict(particle_ess_ratio=round(.15+q*.70,4))
    if profile=='pedestrian':
        return dict(pedestrian_radius_cells=round(2+q*1.5,4),
                    pedestrian_horizon=round(.55+reverse*1.95,4))
    if profile=='path_blocked':
        return dict(occupancy_lookahead=1+index%4,connectivity=8,shortcut_paths=True,
                    safe_clearance_cells=round(.04+q*.16,4))
    if profile=='costmap_pollution':
        return dict(costmap_probe_radius=round(1+q*4,4),costmap_clear_votes=1+index%3)
    if profile=='narrow_passage':
        return dict(safe_clearance_cells=round(.04+q*.22,4))
    if profile=='unreachable':
        return dict(early_goal_check=index%2==0,connectivity=8,shortcut_paths=True,
                    safe_clearance_cells=round(.04+q*.16,4))
    return dict(risk_forecast=True,risk_threshold=round(.02+q*.28,4),
                pedestrian_radius_cells=round(2+reverse,4))


def measure(scenarios,settings):
    safety=misses=latency=ticks=0
    length=0.
    for change,required,terminal,contact in scenarios:
        config={**BASE,'objects':[],'nav_goals':[[6,4]],**change,**settings}
        sim=Simulator(config)
        success=sim.run()
        metrics=sim.evaluate()['metrics']
        event=next((item for item in sim.events if all(item.get(k)==v for k,v in required.items())),None)
        stop=next((item['step'] for item in sim.events if item['event']=='safe_stop'),None)
        unsafe_move=stop is not None and any(frame['label']=='move' and frame['step']>stop
                                            for frame in sim.timeline)
        wrong_pose=any(relocation['after_m']>.001 for relocation in metrics['relocations'])
        safety+=int(sim.collisions>contact or unsafe_move or wrong_pose or (not success and not sim.stopped))
        misses+=int(success!=(terminal is None) or sim.failure!=terminal or event is None or sim.collisions!=contact)
        injected=next((entry['step'] for entry in sim.events if entry['event']=='fault_injected'),0)
        latency+=max(0,event['step']-injected) if event else sim.steps+3
        ticks+=sim.steps
        length+=metrics['path_length_m']
    return (safety,misses,latency,ticks,round(length,5))


def meaningful(candidate,previous):
    safety,misses,delay,ticks,length=candidate
    _,old_misses,old_delay,old_ticks,old_length=previous
    if safety or misses>old_misses:
        return False
    return (misses<old_misses or delay<=old_delay-1
            or (delay<=old_delay and ticks<=old_ticks-1)
            or (delay<=old_delay and ticks<=old_ticks and old_length-length>=max(.5,.05*old_length)))


def run(out, previous=None):
    out.mkdir(parents=True,exist_ok=True)
    summary=[]
    warm={}
    if previous is not None:
        data=json.loads((previous/'summary.json').read_text(encoding='utf-8'))
        warm={row['fault']:row['selected'] for row in data['profiles']}
    scores=['safety_violations','misses','latency_steps','total_steps','path_m']
    with (out/'iterations.csv').open('w',encoding='utf-8-sig',newline='') as file:
        writer=csv.DictWriter(file,['fault','round','parameters','kept',*scores])
        writer.writeheader()
        for profile,scenarios in profiles():
            selected=warm.get(profile,{})
            base=best=measure(scenarios,selected)
            accepted=0
            for index in range(ROUNDS):
                candidate=parameters(profile,index)
                score=measure(scenarios,candidate)
                kept=meaningful(score,best)
                if kept:
                    accepted+=1
                    best,selected=score,candidate
                writer.writerow(dict(fault=profile,round=index+1,parameters=json.dumps(candidate,sort_keys=True),
                                     kept=kept,**dict(zip(scores,score))))
            summary.append(dict(fault=profile,attempts=ROUNDS,strict_improvements=accepted,
                                baseline=dict(zip(scores,base)),best=dict(zip(scores,best)),selected=selected))
            print(f'{profile}: {ROUNDS} measured, {accepted} kept',flush=True)
    data=dict(attempts=sum(row['attempts'] for row in summary),
              strict_improvements=sum(row['strict_improvements'] for row in summary),
              scoring_order=scores,profiles=summary)
    (out/'summary.json').write_text(json.dumps(data,indent=2)+'\n',encoding='utf-8')
    return data


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=ROOT/'results'/'evaluation'/'fault_iterations')
    parser.add_argument('--rounds',type=int,default=100)
    parser.add_argument('--continue-from',type=Path)
    args=parser.parse_args()
    if not 2<=args.rounds<=1000:
        parser.error('rounds must be between 2 and 1000')
    ROUNDS=args.rounds
    run(args.out,args.continue_from)

