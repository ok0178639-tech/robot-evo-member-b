"""Rebuild evidence, then independently check saved files and trace invariants."""
import argparse
import csv
import hashlib
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path
from pressure_probes import grasp_examples
from evaluate import BASE, OUT, ROOT, run
from advanced_suite import run as advanced_run
from operation_iterations import catalog_trials
from recovery_upgrade import run as recovery_run
from large_suite import run as large_run
from vision_acceptance import run as vision_run, run_extended as vision_run_extended
from .evaluator import MissionAdapter as RobotAdapter
from curves import sample
from simulator import crossing_cells


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def check_local_clearance(grid,blocked,x,y,radius,directory,step):
    half=radius+.5
    for iy in range(math.ceil(y-half),math.floor(y+half)+1):
        for ix in range(math.ceil(x-half),math.floor(x+half)+1):
            if not (0<=iy<len(grid) and 0<=ix<len(grid[iy])) or grid[iy][ix]=='#' or (ix,iy) in blocked:
                gap=math.hypot(max(abs(x-ix)-.5,0),max(abs(y-iy)-.5,0))
                assert gap>=radius-1e-8, (directory,step,(ix,iy),gap)


def audit(directory):
    config=read(directory/'map.json')
    result=read(directory/'result.json')
    assert all((directory/e).is_file() for e in result['evidence']), directory
    assert result['task_id']==config['task_id']
    assert 0 <= result['risk_score'] <= 1
    metrics=result['metrics']
    frames=read(directory/'trajectory'/'timeline.json')
    assert frames[0]['step']==0 and frames[-1]['step']==metrics['simulation_steps']
    assert all(a['step']<=b['step'] for a,b in zip(frames,frames[1:]))
    assert all(sum(o['state']=='carried' for o in f['items'])==int(f['carried'] is not None) for f in frames)
    for f in frames:
        if f['carried']:
            held=next(o for o in f['items'] if o['id']==f['carried'])
            assert held['state']=='carried' and held['position']==f['pos']
    assert abs(min(f['gap'] for f in frames)-metrics['min_obstacle_clearance_m'])<=.001
    moves=[f for f in frames if f['label']=='move']
    assert len(moves)==metrics['motion_steps']
    length=sum(sum(piece['length'] for piece in frame['motion']) if frame.get('motion')
               else math.dist(previous['pos'],frame['pos'])
               for previous,frame in zip(frames,frames[1:]) if frame['label']=='move')
    assert math.isclose(length,metrics['path_length_cells'],abs_tol=1e-6)
    for previous,frame in zip(frames,frames[1:]):
        if frame['label']!='move':
            continue
        x,y=previous['pos']
        nx,ny=frame['pos']
        if frame.get('motion'):
            size=config.get('cell_size_m',1.)
            radius=config.get('robot',{}).get('radius_m',.22*size)/size+max(.04,config.get('safe_clearance_cells',.04))
            blocked=set(map(tuple,frame['blocked']))
            cursor=previous['pose']
            for piece in frame['motion']:
                assert math.dist(cursor,piece['start'])<1e-8
                if piece['kind']=='arc':
                    assert math.isclose(math.dist(piece['start'],piece['center'])*abs(piece['sweep']),piece['length'])
                    assert math.isclose(math.dist(piece['start'],piece['center']),math.dist(piece['end'],piece['center']))
                for k in range(21):
                    (qx,qy),_=sample(piece,k/20)
                    check_local_clearance(config['map'],blocked,qx,qy,radius,directory,frame['step'])
                cursor=piece['end']
            assert math.dist(cursor,frame['pose'])<1e-8
        elif config.get('shortcut_paths',False):
            assert 0 < math.dist((x,y),(nx,ny)) <= 2.5
            size=config.get('cell_size_m',1.)
            radius=config.get('robot',{}).get('radius_m',.22*size)/size+max(.04,config.get('safe_clearance_cells',.04))
            # Dense independent samples check point-to-square distances.
            blocked=set(map(tuple,frame['blocked']))
            for k in range(21):
                qx,qy=x+(nx-x)*k/20,y+(ny-y)*k/20
                check_local_clearance(config['map'],blocked,qx,qy,radius,directory,frame['step'])
        else:
            assert 0 < math.dist((x,y),(nx,ny)) <= math.sqrt(2)
            if nx!=x and ny!=y:
                assert config.get('connectivity',4)==8
                for px,py in crossing_cells((x,y),(nx,ny)):
                    assert config['map'][py][px]!='#' and [px,py] not in frame['blocked']
    csv_path=directory/'trajectory'/'base_path.csv'
    with csv_path.open(encoding='utf-8-sig') as file:
        points=list(csv.DictReader(file))
    assert [int(p['sample']) for p in points]==list(range(len(points)))
    assert [int(p['step']) for p in points]==sorted(int(p['step']) for p in points)
    assert list(map(int,(points[-1]['x'],points[-1]['y'])))==frames[-1]['pos']
    observations=read(directory/'observations.json')
    assert [o['step'] for o in observations]==sorted(set(o['step'] for o in observations))
    operations=read(directory/'trajectory'/'manipulation.json')
    events=read(directory/'logs'/'execution.json')
    assert operations==[{k:v for k,v in event.items() if k!='event'}
                         for event in events if event['event']=='manipulation']
    assert all(config['map'][f['pos'][1]][f['pos'][0]]!='#' for f in frames)
    if metrics['success']:
        assert all(o['position']==config['destination'] and o['state']=='placed' for o in frames[-1]['items'])
        assert frames[-1]['pos']==metrics.get('return_goal',config.get('return_position',config['start']))
    else:
        stops=[i for i,f in enumerate(frames) if f['label']=='safe_stop']
        assert stops and not any(f['label'] in ('move','manipulation') for f in frames[stops[0]+1:])
    replay=(directory/'trajectory'/'replay.html').read_text(encoding='utf-8')
    embedded=replay.split('<script type="application/json" id="data">',1)[1].split('</script>',1)[0]
    replay_payload=json.loads(embedded)
    assert replay_payload['frames']==frames
    assert replay_payload['result']==result
    # Regenerate from the exported configuration and compare full deterministic results.
    again=RobotAdapter(directory/'map.json')
    again.run()
    assert again.evaluate()==result
    encoded=json.dumps(again.timeline,ensure_ascii=True)
    assert json.loads(encoded)==frames
    with tempfile.TemporaryDirectory(prefix='robot_evidence_') as temp:
        reproduced=again.export_result(temp)
        # Compare JSON objects for map.json. Equivalent config may omit defaults.
        first=read(directory/'map.json')
        second=read(reproduced/'map.json')
        if 'sensor_mode' not in first:
            first['sensor_mode']='simulation'
        assert first==second, (directory,'map.json')
        for evidence in result['evidence']:
            if evidence=='map.json':
                continue
            assert (directory/evidence).read_bytes()==(reproduced/evidence).read_bytes(), (directory,evidence)
    return dict(task=config['task_id'],planner=config.get('planner','astar'),frames=len(frames),
                timeline_sha256=hashlib.sha256(encoded.encode()).hexdigest(),
                evidence_sha256={name:hashlib.sha256((directory/name).read_bytes()).hexdigest()
                                 for name in sorted(result['evidence']+['result.json'])})


def main():
    if not __debug__:
        raise RuntimeError('verification requires Python assertions enabled')
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=OUT)
    args=parser.parse_args()
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    proc=subprocess.run([sys.executable,'-m','unittest','discover','-s',str(ROOT/'tests'),'-v'],
                        stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    (out/'test_results.txt').write_bytes(proc.stdout)
    proc.check_returncode()
    directories=run(out)
    directories.extend(advanced_run(BASE,out))
    directories.extend(catalog_trials(out/'catalog'))
    directories.extend(recovery_run(out))
    directories.extend(large_run(out))
    directories.extend(grasp_examples(out))
    vision_run(out/'pixel_vision')
    vision_run_extended(out/'pixel_vision')
    for name, expected in [('adapter_demo',None),('recorded_blackout','lidar_blackout')]:
        adapter=RobotAdapter(ROOT/'scenarios'/f'{name}.json')
        assert adapter.run()==(expected is None)
        assert adapter.failure==expected
        directories.append(adapter.export_result(out/f'integration_{name}'))
    records=[dict(audit(directory), directory=directory.relative_to(out).as_posix())
             for directory in sorted(directories)]
    (out/'verification.json').write_text(json.dumps(dict(python=sys.version,verified_runs=records),indent=2),encoding='utf-8')
    print(f'{len(records)} evidence directories verified and replayed')


if __name__=='__main__':
    main()

