"""Measured candidate changes for mobile operation and A–N innovations."""
import argparse
import csv
import itertools
import json
import math
import random
from statistics import median
from time import perf_counter
from copy import deepcopy
from pathlib import Path

from advanced_suite import event_matches, export_checked, fault, save
from catalog import CATALOG, measure as shape_measure, recognize, recognize_reference
from evaluate import BASE
import fault_iterations as navigation_iterations
from fault_iterations import meaningful, measure, parameters, profiles
from innovation import default_skills, learn_memory
from simulator import ROOT, Simulator

ROUNDS=100


def catalog_trials(out):
    labels=list(CATALOG)
    checks=[]
    for seed in range(12):
        rng=random.Random(9102+seed)
        for label in labels:
            raw=shape_measure(label,rng,noise=.024)
            actual,error=recognize(raw)
            checks.append(dict(seed=seed,expected=label,actual=actual,error=error))
    measured=[shape_measure(k,random.Random(2801+i),noise=.023)
              for i,k in enumerate(labels*12)]
    assert [recognize(raw) for raw in measured]==[recognize_reference(raw) for raw in measured]

    def timing(classifier):
        trials=[]
        for _ in range(5):
            start=perf_counter()
            for raw in measured:
                classifier(raw)
            trials.append((perf_counter()-start)*1000/len(measured))
        return median(trials)

    baseline,optimized=timing(recognize_reference),timing(recognize)
    save(out/'catalog_timing.json',dict(samples=len(measured),repeats=5,unit='ms per observation',
                                       baseline=round(baseline,6),optimized=round(optimized,6),
                                       speedup=round(baseline/optimized,3),
                                       distance_evaluations_reference=100,distance_evaluations_optimized=20))

    rng=random.Random(227)
    unknown=[recognize(tuple(rng.uniform(0,1) for _ in range(8)))[0] for _ in range(200)]
    accuracy=sum(row['expected']==row['actual'] for row in checks)/len(checks)
    rejected=unknown.count('unknown')
    assert accuracy>=.99 and rejected>=198
    save(out/'catalog_validation.json',dict(classes=len(labels),in_catalog=len(checks),accuracy=accuracy,
                                           unknown=len(unknown),rejected=rejected,checks=checks))

    locations=[[2,1],[3,1],[4,1],[5,1],[6,1],[2,2],[3,2],[4,2],[5,2],[6,2]]
    layout=['########','#......#','#......#','#......#','########']
    directories=[]
    for start in range(0,len(labels),10):
        name=f'catalog_batch_{start//10+1:02}'
        config=dict(BASE,task_id=name,map=layout,start=[1,1],destination=[6,3],seed=720+start,
                    recognition_mode='catalog',order='route_cost',
                    objects=[dict(id=f'part_{i:03}',category=label,position=position,rgb=[160,151,138])
                             for i,(label,position) in enumerate(zip(labels[start:start+10],locations),start+1)])
        path=out/name
        sim=export_checked(config,None,{},path)
        seen={e['category'] for e in sim.events if e['event']=='identified'}
        assert seen==set(labels[start:start+10])
        assert len([act for act in sim.operations if act['action']=='place' and act['success']])==10
        directories.append(path)
    return directories


def operation_profiles():
    carry=deepcopy(BASE['objects'])
    mismatch=[dict(carry[0],grip_only='soft'),dict(carry[1],grip_only='firm')]
    for name,cases in [
        ('work_area',[(dict(nav_goals=[[3,2],[9,2],[3,6],[12,6]]),{'event':'task_finished'},None,0)]),
        ('grasp_order',[(dict(objects=list(reversed(carry))),{'event':'task_order'},None,0)]),
        ('carry_and_place',[(dict(objects=carry),{'event':'manipulation','action':'place','success':True},None,0)]),
        ('retry_strategy',[(dict(objects=mismatch),{'event':'grasp_strategy_changed'},None,0),
                           (dict(objects=carry,grasp_failures=3),{'event':'grasp_retry'},None,0)]),
        ('moving_target',[(dict(objects=carry,faults=[fault('move_object',object_id='box_1',position=[3,3])]),
                           {'event':'target_updated'},None,0)]),
        ('new_obstacle',[(dict(objects=carry,faults=[fault('path_blocked',4,position=[3,3])]),{'action':'replan'},None,0),
                         (dict(faults=[fault('lidar_blackout',4)]),{'event':'safe_stop'},'lidar_blackout',0)]),
        ('safe_return',[(dict(objects=carry,return_position=[0,0],return_alternatives=[[2,6],[1,1]]),
                         {'event':'return_alternative'},None,0)]),
    ]:
        yield name,cases


def operation_parameters(name,index):
    q=index/(ROUNDS-1)
    config=dict(connectivity=8,shortcut_paths=index%4!=0,
                safe_clearance_cells=round(.04+.18*q,4))
    if name in ('grasp_order','carry_and_place'):
        config['order']=('route_cost','nearest','input')[index%3]
    if name=='retry_strategy':
        config.update(adaptive_grasp=True,initial_grip=('standard','soft','firm')[index%3],
                      grasp_retry_limit=2+index%5)
    if name=='moving_target':
        config.update(recognition_mode='shape_color',follow_moving_target=True,
                      shape_sensor_range=round(1.3+2.5*q,4),marker_cache_steps=1+index%3)
    if name=='new_obstacle':
        config['occupancy_lookahead']=1+index%3
    if name=='safe_return':
        config['return_alternatives']=([[2,6],[1,1]],[[1,1],[2,6]],[[12,6],[2,6]])[index%3]
    return config


def recognition_benchmark(seed=94214):
    rng=random.Random(seed)
    pairs=[(label,shape_measure(label,rng,noise=.042)) for label in CATALOG for _ in range(3)]
    known=list(CATALOG.values())
    for i in range(60):
        a,b=rng.sample(known,2)
        pairs.append(('unknown',tuple((x+y)/2 for x,y in zip(a,b))))

    def score(settings):
        threshold=settings.get('threshold',.095)
        separation=settings.get('separation',.045)
        wrong=misses=0
        for label,raw in pairs:
            found,_=recognize(raw,threshold,separation)
            wrong+=int(found!='unknown' and found!=label)
            misses+=int(found=='unknown' and label!='unknown')
        return (wrong,misses,0,0,0.)

    return score


def memory_sample():
    cfg=dict(BASE,objects=[],nav_goals=[[6,4]],faults=[
        fault('pedestrian',position=[2,1],duration=2),
        fault('path_blocked',3,position=[1,2]),
        fault('lidar_dropout',7,duration=2)])
    sim=Simulator(cfg)
    assert sim.run()
    return learn_memory(sim)


def memory_measure(memory,settings,check_sources,seed=None):
    cfg=dict(BASE,task_id='memory_iteration',multi_memory=settings.get('memory'),faults=[
        fault('pedestrian',position=[4,1],duration=1),
        fault('path_blocked',2,position=[2,2]),
        fault('lidar_dropout',7,duration=2)])
    if seed is not None:
        cfg['seed']=seed
    sim=Simulator(cfg)
    success=sim.run()
    required=('pedestrian_detected','memory_sensor_hold','memory_replan')
    if check_sources:
        required+=('memory_applied',)
    misses=sum(not event_matches(sim,{'event':event}) for event in required)+int(not success)
    return (sim.collisions,misses,0,sim.steps,sim.evaluate()['metrics']['path_length_m'])


def skill_measure(settings,kind='lidar_dropout'):
    cfg=dict(BASE,faults=[fault(kind,2,duration=2)])
    if settings.get('control_wait'):
        cfg['faults'].append(fault('control_delay',7,duration=settings['control_wait']))
    reference=Simulator(cfg)
    reference.run()
    candidate=Simulator(cfg)
    candidate.skills=default_skills().clone()
    mode=settings.get('mode')
    if mode:
        candidate.skills.add('diagnostic_report',lambda robot:
            {key:robot.observe()[key] for key in mode})
    candidate.run()
    equal=(reference.events==candidate.events and reference.evaluate()==candidate.evaluate())
    study={'lidar','tf','position','stopped'}
    if mode:
        study-=candidate.skills.invoke('diagnostic_report',candidate).keys()
    return (int(not equal),len(study),0,0,0.)


def release_measure(settings,seed=None):
    params=settings.get('parameters',{})
    errors=safety=steps=0
    for cfg,expected in [(dict(BASE),None),
                         (dict(BASE,seed=876,grasp_failures=2),None),
                         (dict(BASE,faults=[fault('lidar_blackout')]),'lidar_blackout'),
                         (dict(BASE,faults=[fault('tf_interrupt')]),'tf_interrupt')]:
        if seed is not None:
            cfg['seed']=seed+cfg.get('seed',0)
        sim=Simulator(dict(cfg,**params))
        passed=sim.run()
        errors+=int(passed!=(expected is None) or sim.failure!=expected)
        safety+=sim.collisions
        steps+=sim.steps
    return (safety,errors,0,steps,0.)


def generation_measure(settings,shift=0):
    optional=settings.get('faults',[])
    checks=[]
    known={f['type'] for f in optional}
    for fault_spec in optional:
        config=dict(BASE,faults=[dict(fault_spec,step=fault_spec.get('step',1)+shift)])
        if fault_spec['type']=='sensor_noise':
            config.update(scan_noise_cells=fault_spec['noise'],faults=[],seed=BASE['seed']+shift)
        sim=Simulator(config)
        sim.run()
        evidence={'pedestrian':'pedestrian_detected','sensor_noise':'localization_mismatch',
                  'path_blocked':'recovery','control_delay':'control_wait','move_object':'target_updated'}
        checks.append(any(e['event']==evidence[fault_spec['type']] for e in sim.events) and sim.collisions==0)
    return (sum(not check for check in checks),5-len(known),0,0,0.)


def innovation_profiles():
    base_cases=dict(profiles())
    for label,source in [('B','kidnap'),('E','pedestrian'),('G','costmap_pollution'),('H','unreachable')]:
        yield label,lambda p,s=source:measure(base_cases[s],p),lambda i,s=source:parameters(s,i)
    yield 'C',lambda p:measure(base_cases['lidar_dropout']+base_cases['lidar_blackout'],p),lambda i:parameters('lidar_dropout',i)
    yield 'D',lambda p:measure(base_cases['tf']+base_cases['odom_drift'],p),lambda i:dict(parameters('tf',i),**parameters('odom_drift',i))
    a_cases=[(dict(faults=[fault('pedestrian',position=[4,1],duration=1)]),
              {'event':'risk_warning'},None,0)]
    yield 'A',lambda p:measure(a_cases,p),lambda i:dict(risk_forecast=True,risk_threshold=round(.035+i*.0012,4))
    f_cases=[(dict(nav_goals=[[12,6]]),{'event':'task_finished'},None,0)]
    def paired(settings):
        a=measure(f_cases,dict(settings,planner='astar'))
        b=measure(f_cases,dict(settings,planner='dijkstra'))
        return tuple(x+y for x,y in zip(a,b))
    yield 'F',paired,lambda i:operation_parameters('work_area',i)
    i_cases=dict(operation_profiles())['grasp_order']
    yield 'I',lambda p:measure(i_cases,p),lambda i:operation_parameters('grasp_order',i)
    memory=memory_sample()
    def memories(index):
        value=deepcopy(memory)
        value['spatial']['recommended_radius']=2+index%3
        value['temporal']['fresh_scans']=1+index%2
        value['episodic']['failure_rate']=round(index/(ROUNDS-1),4)
        if index%4==0:
            value['semantic']['actions'].pop('path_blocked',None)
        return {'memory':value}
    yield 'J',lambda p:memory_measure(memory,p,False),memories
    yield 'K',lambda p:memory_measure(memory,p,True),memories
    keys=['lidar','tf','position','stopped','objects','carried','observed_markers']
    subsets=[list(combo) for count in range(1,len(keys)+1) for combo in itertools.combinations(keys,count)]
    yield 'L',skill_measure,lambda i:(dict(mode=subsets[i]) if i<len(subsets)
                                   else dict(mode=subsets[i%len(subsets)],control_wait=1+i//len(subsets)))
    def generated(index):
        return dict(faults=[
            fault('pedestrian',position=[3,1],velocity=(-1,0) if index%2 else (0,1),duration=2),
            fault('sensor_noise',noise=1+index%2),
            fault('path_blocked',position=[1,2] if index%2 else [2,2]),
            fault('control_delay',step=1+index//7,duration=1+index%7),
            fault('move_object',object_id='box_1',position=[3,3+index%2]),
        ])
    yield 'M',generation_measure,generated
    yield 'N',release_measure,lambda i:dict(parameters=dict(connectivity=8,shortcut_paths=True,
                                                            rounded_paths=i%2==0,max_navigation_steps=3+i))


def run_rounds(out, group, entries, previous=None):
    out.mkdir(parents=True,exist_ok=True)
    columns=['safety_violations','misses','latency_steps','total_steps','path_m']
    summary=[]
    warm={}
    if previous is not None:
        rows=json.loads((previous/f'{group}_summary.json').read_text(encoding='utf-8'))
        warm={row['topic']:row['selected'] for row in rows}
    with (out/f'{group}_iterations.csv').open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.DictWriter(handle,['topic','round','parameters','kept',*columns])
        writer.writeheader()
        for topic,evaluator,generate in entries:
            selected=warm.get(topic,{})
            base=best=evaluator(selected)
            accepted=0
            for index in range(ROUNDS):
                config=generate(index)
                score=evaluator(config)
                kept=meaningful(score,best)
                if kept:
                    accepted+=1
                    best,selected=score,config
                writer.writerow(dict(topic=topic,round=index+1,parameters=json.dumps(config,ensure_ascii=False,sort_keys=True),
                                     kept=kept,**dict(zip(columns,score))))
            summary.append(dict(topic=topic,attempts=ROUNDS,meaningful_improvements=accepted,selected=selected,
                                baseline=dict(zip(columns,base)),best=dict(zip(columns,best))))
            print(f'{group} {topic}: {ROUNDS} measured, {accepted} kept',flush=True)
    save(out/f'{group}_summary.json',summary)
    return summary


def run(out,previous=None):
    recognition=recognition_benchmark()
    entries=[(name,lambda p,cases=cases:measure(cases,p),lambda i,n=name:operation_parameters(n,i))
             for name,cases in operation_profiles()]
    entries.insert(1,('recognition',recognition,lambda i:dict(threshold=round(.06+i*.00099 if ROUNDS==100 else .05+i*.11/(ROUNDS-1),5),
                                                            separation=round(.02+(i*19%100)*.0006,5))))
    mobile=run_rounds(out,'mobile',entries,previous)
    innovations=run_rounds(out,'innovation',innovation_profiles(),previous)
    return mobile,innovations


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=ROOT/'results'/'evaluation'/'fault_iterations')
    parser.add_argument('--rounds',type=int,default=100)
    parser.add_argument('--continue-from',type=Path)
    args=parser.parse_args()
    if not 2<=args.rounds<=1000:
        parser.error('rounds must be between 2 and 1000')
    ROUNDS=args.rounds
    navigation_iterations.ROUNDS=args.rounds
    run(args.out,args.continue_from)

