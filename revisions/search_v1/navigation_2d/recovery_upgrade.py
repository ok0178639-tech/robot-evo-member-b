"""Holdout benchmark for stationary scan consensus and compound sensor recovery."""
import csv
import json
from pathlib import Path

from adapter import read_json
from evaluate import BASE
from simulator import ROOT, Simulator

HOLDOUT_SEEDS=range(1901,1913)
BUDGET=10
METHODS={
    'exact':{},
    'single_frame_nearest':{'scan_match_limit':1.,'scan_match_separation':.125},
    'stationary_consensus':{'scan_error_bound':1,'scan_confirmation_budget':BUDGET},
}


def fault(kind,step=1,**kwargs):
    return dict(type=kind,step=step,**kwargs)


def cases():
    fixtures=[
        ('original',BASE,[9,3]),
        ('rounded',read_json(ROOT/'scenarios'/'demo_rounded.json'),[9,3]),
        ('narrow_loop',read_json(ROOT/'scenarios'/'complex'/'complex_03.json'),[26,11]),
        ('staggered_storage',read_json(ROOT/'scenarios'/'complex'/'complex_06.json'),[16,11]),
    ]
    for fixture,config,moved in fixtures:
        base=dict(config)
        # These three policies receive the same spatial input and fault sequence.
        for key in ('scan_error_bound','scan_confirmation_budget','scan_match_limit','scan_match_separation'):
            base.pop(key,None)
        base.update(objects=[],nav_goals=[config['destination']],scan_noise_cells=1)
        for name,faults in [
            ('kidnap',[fault('kidnap',position=moved)]),
            ('odom_drift',[fault('odom_drift',rate=.8,duration=2)]),
            ('kidnap_dropout_tf',[fault('kidnap',position=moved),
                                  fault('lidar_dropout',duration=1),fault('tf_delay',2,duration=1)]),
        ]:
            for seed in HOLDOUT_SEEDS:
                yield fixture,name,dict(base,task_id=f'{fixture}_{name}_{seed}',seed=seed,faults=faults)


def run_probe(config,method):
    sim=Simulator(dict(config,**METHODS[method]))
    success=sim.run()
    holds={e['step'] for e in sim.events if e['event']=='localization_hold'}
    moved={f['step'] for f in sim.timeline if f['label']=='move'}
    matched=[r for r in sim.relocations if r['after_m']<=1e-6]
    return sim,dict(success=success,wrong_pose=sum(r['after_m']>1e-6 for r in sim.relocations),
                    collisions=sim.collisions,terminal=sim.failure or '',ticks=sim.steps,
                    localization_hold_steps=len(holds),moves_during_hold=len(holds&moved),
                    correct_relocation_step=matched[0]['step'] if matched else '')


def summarize(rows):
    return dict(cases=len(rows),success=sum(r['success'] for r in rows),
                wrong_pose=sum(r['wrong_pose'] for r in rows),collisions=sum(r['collisions'] for r in rows),
                moves_during_hold=sum(r['moves_during_hold'] for r in rows),
                safe_stops=sum(not r['success'] and bool(r['terminal']) for r in rows))


def compound_fault_config():
    return dict(BASE,task_id='separated_dropouts_with_stale_tf',objects=[],nav_goals=[[6,4]],
                lidar_resume_frames=2,faults=[
                    fault('lidar_dropout' if t%2 else 'tf_delay',t,duration=1)
                    for t in (1,2,3,4,5)
                ])


def verify_examples(out):
    cases=(
        (compound_fault_config(),None),
        (dict(BASE,task_id='ambiguous_consensus_stop',objects=[],nav_goals=[[6,4]],
              scan_error_bound=0,scan_confirmation_budget=4,scan_directions=4,
              faults=[fault('kidnap',position=[5,4])]),'localization_ambiguous'),
        (dict(BASE,task_id='noisy_particle_recovery',objects=[],nav_goals=[[6,4]],
              seed=1906,scan_noise_cells=1,scan_error_bound=1,
              scan_confirmation_budget=BUDGET,particle_localizer=True,
              faults=[fault('particle_degeneracy')]),None),
    )
    directories=[]
    for config,expected in cases:
        sim=Simulator(config)
        assert sim.run()==(expected is None) and sim.failure==expected
        assert sim.collisions==0
        if config['task_id'].startswith('separated'):
            misses=[e for e in sim.events if e['event']=='sensor_missing']
            assert [e['consecutive'] for e in misses]==[1,1,1]
            fresh=[e['step'] for e in sim.events if e.get('action')=='wait_for_fresh_scan']
            assert fresh==[7] and not any(f['label']=='move' and f['step']<7 for f in sim.timeline)
        elif expected:
            assert sim.stopped and sim.movement_steps==0
        else:
            assert any(e['event']=='particles_reseeded' for e in sim.events)
            assert all(r['after_m']==0 for r in sim.relocations)
        directory=out/config['task_id']
        sim.export_result(directory)
        directories.append(directory)
    return directories


def run(out):
    out=out/'recovery_upgrade'
    out.mkdir(parents=True,exist_ok=True)
    rows=[]
    for fixture,name,config in cases():
        for method in METHODS:
            sim,result=run_probe(config,method)
            rows.append(dict(method=method,map=fixture,fault=name,seed=config['seed'],**result))
            if method=='stationary_consensus' and fixture=='narrow_loop' and name=='kidnap_dropout_tf' and config['seed']==1901:
                assert result['success'] and sim.relocations
                example=out/'noisy_joint_recovery'
                sim.export_result(example)
    directories=[example,*verify_examples(out)]
    summary={key:summarize([r for r in rows if r['method']==key]) for key in METHODS}
    improved=summary['stationary_consensus']
    assert improved['success']>=.85*improved['cases']
    assert improved['success']>summary['exact']['success']
    assert improved['wrong_pose']==improved['collisions']==improved['moves_during_hold']==0
    with (out/'holdout.csv').open('w',newline='',encoding='utf-8-sig') as handle:
        writer=csv.DictWriter(handle,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (out/'holdout_summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    print('Noisy localization holdout:',summary,flush=True)
    return directories

