"""Generate and execute acceptance evidence for the expanded project."""
import hashlib
import json
import random
from html import escape
from pathlib import Path

from adapter import read_json
from innovation import default_skills, learn_memory
from simulator import ROOT, Simulator


def event_matches(simulator, criteria):
    return any(all(event.get(k)==v for k,v in criteria.items()) for event in simulator.events)


def export_checked(config, expected, event, directory):
    sim=Simulator(config)
    success=sim.run()
    if success!=(expected is None) or sim.failure!=expected or sim.collisions:
        raise AssertionError((config['task_id'],expected,sim.evaluate()))
    if event and not event_matches(sim,event):
        raise AssertionError((config['task_id'],event))
    if not success:
        assert sim.stopped and event_matches(sim,{'event':'safe_stop'})
    sim.export_result(directory)
    return sim


def save(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def fault(kind,step=1,**extra):
    return dict(type=kind,step=step,**extra)


def complexity(out):
    trials=[]
    expectations=[
        (None,{'action':'wait_for_fresh_scan'}),(None,{'failure':'tf_delay','action':'wait_for_valid_transform'}),
        (None,{'failure':'odom_drift','action':'scan_match_relocalization'}),
        (None,{'event':'costmap_cleaned'}),(None,{'event':'pedestrian_detected'}),(None,{'action':'replan'}),
        ('lidar_blackout',{}),('tf_interrupt',{}),('unreachable',{'reason':'occupied_goal'}),
        ('manipulation_failed',{'event':'recognition_failed'}),
    ]
    directories=[]
    signatures=set()
    for index,(reason,event) in enumerate(expectations,1):
        cfg=read_json(ROOT/'scenarios'/'complex'/f'complex_{index:02}.json')
        signature=tuple(cfg['map'])
        assert signature not in signatures
        signatures.add(signature)
        assert len({item['shape'] for item in cfg['obstacle_models']})>=5
        directory=out/'complex'/cfg['task_id']
        simulator=export_checked(cfg,reason,event,directory)
        result=simulator.evaluate()
        if reason is None:
            identity={e['category'] for e in simulator.events if e['event']=='identified' and 'measured_shape' in e}
            assert identity=={'box','bottle','tool'}
            assert result['metrics']['arc_pieces']>0
        trials.append(dict(scene=cfg['task_id'],name=cfg['display_name'],status=result['status'],
                           failure=simulator.failure,path=round(result['metrics']['path_length_m'],2),
                           arc_pieces=result['metrics']['arc_pieces'],
                           obstacles=len(cfg['obstacle_models']),directory=directory.relative_to(out).as_posix()))
        directories.append(directory)
    assert sum(t['status']=='success' for t in trials)==6
    save(out/'complex_summary.json',trials)
    report=['# 十张复杂路况验收','',
            '|场景|布局|3D 模型数|结果|故障或终止原因|实走米|圆弧段数|',
            '|---|---|---:|---|---|---:|---:|']
    for t in trials:
        report.append(f"|{t['scene']}|{t['name']}|{t['obstacles']}|{t['status']}|{t['failure'] or '完成搬运与返回'}|{t['path']:.2f}|{t['arc_pieces']}|")
    report+=['','6 个完整成功及 4 个预期失败，十组的碰撞计数均为 0。3D 障碍物带形状和高度的投影视图，避障按二维保守占用计算。','']
    (out/'COMPLEX.md').write_text('\n'.join(report),encoding='utf-8')
    cards=[]
    for row in trials:
        status='完成搬运并返回' if row['status']=='success' else '预期安全停止'
        path=row['directory']+'/trajectory/replay.html'
        cards.append(f'<a href="{path}"><small>{row["scene"]}</small><strong>{escape(row["name"])}</strong>'
                     f'<span>{status} · {row["obstacles"]} 个立体障碍</span>'
                     f'<span>行驶 {row["path"]:.2f} m · {row["arc_pieces"]} 个圆弧段</span></a>')
    page='''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>十张复杂路况</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf3f3;color:#182831;font:16px/1.5 system-ui,sans-serif}
main{padding:28px 18px;max-width:1120px;margin:auto}h1{margin:0;font-size:36px}
p{margin:6px 0 20px;color:#526570}section{display:grid;grid-template-columns:repeat(auto-fit,minmax(205px,1fr));gap:12px}
a{display:grid;gap:5px;text-decoration:none;color:inherit;background:#fff;padding:16px;border:1px solid #d8e1e4;border-radius:12px}
a:hover,a:focus-visible{border-color:#178b7e;background:#f8fffd}small,span{color:#516972;font-size:13px}strong{font-size:19px}
</style><main><h1>十张复杂路况</h1><p>6 个完整搬运任务 · 4 个预期安全停止。选择场景查看路线和故障证据。</p><section>'''
    (out/'complex_index.html').write_text(page+''.join(cards)+'</section></main></html>',encoding='utf-8')

    return directories,trials


def transfer(base,out):
    source_cfg=dict(base,task_id='navigation_experience',objects=[],nav_goals=[[6,4]],
                    faults=[fault('pedestrian',position=[2,1],duration=2),
                            fault('path_blocked',3,position=[1,2]),fault('lidar_dropout',7,duration=2)])
    source_path=out/'navigation_experience'
    source=export_checked(source_cfg,None,{'action':'wait_for_fresh_scan'},source_path)
    memory=learn_memory(source)
    save(out/'multi_memory.json',memory)
    grid=base['map'][:]
    grid[4]='#.......#.....#'
    target=dict(base,map=grid,faults=[fault('pedestrian',position=[4,1],duration=1),
                                     fault('path_blocked',2,position=[2,2]),fault('lidar_dropout',7,duration=2)])
    comparison=[]
    directories=[source_path]
    for label,stored in [('memory_control',None),('memory_reused',memory)]:
        path=out/label
        sim=export_checked(dict(target,task_id=label,multi_memory=stored),None,{},path)
        comparison.append({action:[e['step'] for e in sim.events if e.get('event')==action]
                           for action in ('pedestrian_detected','memory_sensor_hold','memory_replan','memory_applied')})
        directories.append(path)
    assert all(not v for v in comparison[0].values())
    assert all(comparison[1].values())
    save(out/'memory_comparison.json',dict(control=comparison[0],with_experience=comparison[1]))
    return directories


def difficulty(base,history,out):
    failures=[row for row in history if row['failure']]
    assert len(failures)==4
    sources=[r['scene']+':'+r['failure'] for r in failures]
    seed=int(hashlib.sha256('|'.join(sources).encode()).hexdigest()[:8],16)
    rng=random.Random(seed)
    # Five independent tests distinguish the cause of each induced challenge.
    speed=rng.choice([[-1,0],[0,1]])
    parameters=[
        ('pedestrian_speed',dict(faults=[fault('pedestrian',position=[3,1],velocity=speed,duration=2)]),
         None,{'event':'pedestrian_detected'}),
        ('scan_noise',dict(scan_noise_cells=rng.choice([1,2])), 'localization_ambiguous',{'event':'localization_mismatch'}),
        ('block_location',dict(faults=[fault('path_blocked',position=rng.choice([[1,2],[2,2]]))]),None,{'action':'replan'}),
        ('control_delay',dict(faults=[fault('control_delay',duration=rng.randint(2,4))]),None,{'event':'control_wait'}),
        ('target_position',dict(faults=[fault('move_object',object_id='box_1',position=[3,rng.choice([3,4])])]),
         None,{'event':'target_updated'}),
    ]
    directories=[]
    results=[]
    for i,(kind,change,expected,event) in enumerate(parameters):
        cfg=dict(base,**change,task_id=f'generated_{kind}',seed=(seed+i)%10000)
        path=out/cfg['task_id']
        sim=export_checked(cfg,expected,event,path)
        directories.append(path)
        results.append(dict(parameter=kind,settings=change,task=cfg['task_id'],status=sim.evaluate()['status'],
                            terminal=sim.failure))
    save(out/'difficulty_generation.json',dict(history=sources,seed=seed,generated=results))
    return directories


def skill_regression(base,out):
    stock=default_skills()
    candidate=stock.clone()
    candidate.add('inspect_status',lambda robot: robot.observe())
    cases=[('normal',[]),('dropout',[fault('lidar_dropout',duration=2)]),
           ('blackout',[fault('lidar_blackout')]),('block',[fault('path_blocked',position=[1,2])])]
    checks=[]
    for name,faults in cases:
        sim_a,sim_b=[Simulator(dict(base,faults=faults)) for _ in range(2)]
        sim_a.skills=stock
        sim_b.skills=candidate
        assert candidate.invoke('inspect_status',sim_b)==sim_b.observe()
        assert sim_a.run()==sim_b.run()
        assert sim_a.evaluate()==sim_b.evaluate() and sim_a.events==sim_b.events
        checks.append(dict(case=name,trace_equal=True))
    save(out/'skill_regression.json',dict(before=stock.names(),after=candidate.names(),checks=checks))


def policy_gates(base,out):
    trials={
        'fixed':[(dict(base),None),(dict(base,faults=[fault('path_blocked',position=[1,2])]),None)],
        'random':[(dict(base,seed=seed,grasp_failures=seed%3,
                        faults=[fault('lidar_dropout',step=seed%5+1,duration=2)]),None)
                  for seed in (5,12,88)],
        'extreme':[(dict(base,faults=[fault('lidar_blackout')]),'lidar_blackout'),
                   (dict(base,faults=[fault('tf_interrupt')]),'tf_interrupt'),
                   (dict(base,destination=[0,0]),'unreachable')],
    }
    state=out/'active_policy.json'
    active=dict(name='stable_grid',parameters={'connectivity':4,'shortcut_paths':False,'rounded_paths':False})
    save(state,active)

    def attempt(candidate):
        prior=read_json(state)
        pending=state.with_name('pending_policy.json')
        save(pending,candidate)
        decisions={}
        for family,cases in trials.items():
            results=[]
            for config,expected in cases:
                sim=Simulator(dict(config,**candidate['parameters']))
                sim.run()
                outcome=sim.evaluate()
                metrics=outcome['metrics']
                passed=(metrics['success']==(expected is None) and sim.failure==expected
                        and metrics['collision_count']==0 and metrics['min_obstacle_clearance_m']>=.04
                        and (expected is None or sim.stopped))
                results.append(dict(expected_terminal=expected,status=outcome['status'],terminal=sim.failure,
                                    collisions=metrics['collision_count'],minimum_gap=metrics['min_obstacle_clearance_m'],
                                    passed=passed))
            decisions[family]=results
        allowed=all(r['passed'] for rows in decisions.values() for r in rows)
        if allowed:
            pending.replace(state)
        else:
            pending.unlink()
            assert read_json(state)==prior
        return dict(candidate=candidate['name'],released=allowed,rolled_back=not allowed,
                    active=read_json(state)['name'],checks=decisions)

    accepted=attempt(dict(name='rounded_v2',parameters={'connectivity':8,'shortcut_paths':True,'rounded_paths':True}))
    rejected=attempt(dict(name='insufficient_budget_v3',parameters={'connectivity':8,'shortcut_paths':True,
                                                                   'rounded_paths':True,'max_navigation_steps':1}))
    assert accepted['released'] and rejected['rolled_back'] and rejected['active']=='rounded_v2'
    published=read_json(state)
    consumer=Simulator(dict(base,**published['parameters']))
    assert consumer.run() and consumer.evaluate()['metrics']['arc_pieces']>0
    save(out/'policy_release.json',dict(accepted=accepted,rejected=rejected,active=published,
                                      activated_arc_pieces=consumer.evaluate()['metrics']['arc_pieces']))



def run(base,out):
    directories,history=complexity(out)
    extra=out/'innovations'
    risk=extra/'runtime_warning'
    config=dict(base,task_id='runtime_warning',risk_forecast=True,risk_threshold=.06,
                faults=[fault('pedestrian',position=[4,1],duration=1)])
    sim=export_checked(config,None,{'event':'risk_warning','action':'preemptive_pause'},risk)
    warning=next(e for e in sim.events if e['event']=='risk_warning')
    assert warning['step']==1 and warning['features']['obstacle_distance_cells']==3
    assert not any(frame['label']=='move' and frame['step']==1 for frame in sim.timeline)
    directories.append(risk)
    directories.extend(transfer(base,extra))
    directories.extend(difficulty(base,history,extra))
    for label,change,expect,event in [
        ('particle_reseed',dict(particle_localizer=True,faults=[fault('particle_degeneracy')]),
         None,{'event':'particles_reseeded'}),
        ('narrow_passage',dict(map=['########','#......#','########'],start=[1,1],destination=[6,1],
                              objects=[],nav_goals=[[6,1]],robot={'radius_m':.49},
                              connectivity=8,shortcut_paths=True),
         'narrow_passage',{'reason':'narrow_passage'}),
    ]:
        path=extra/label
        export_checked(dict(base,task_id=label,**change),expect,event,path)
        directories.append(path)
    skill_regression(base,extra)
    policy_gates(base,extra)
    print('Complex routes: 6 completed, 4 prescribed safe stops; advanced innovation gates passed')
    return directories

