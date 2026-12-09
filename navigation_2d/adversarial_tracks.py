"""Five hundred accepted destination-policy updates on independently challenged tracks."""
import argparse
import csv
import json
import math
import random
from pathlib import Path

from adapter import read_json
from route_index import encode, fingerprint, make_field
from simulator import ROOT, Simulator

GOALS_PER_TRACK=50


def find_route(sim,start,goal,blocked=(),field=None):
    sim.known_blocked=set(blocked)
    sim.goal_fields={} if field is None else {goal:field}
    before=sim.expanded_nodes
    path=sim.plan(start,goal)
    expanded=sim.expanded_nodes-before
    if not path:
        return None,expanded,0.
    assert path[0]==start and path[-1]==goal
    assert all(sim.grid[y][x]!='#' and (x,y) not in blocked
               for a,b in zip(path,path[1:]) for x,y in sim.segment_cells(a,b))
    return path,expanded,sum(math.dist(a,b) for a,b in zip(path,path[1:]))


def block_on_path(sim,points,start,goal):
    choices=list(range(1,len(points)-1))
    choices.sort(key=lambda i:abs(i-len(points)//2))
    for index in choices[:20]:
        a,b=points[index-1:index+1]
        for obstruction in sim.segment_cells(a,b):
            if obstruction in (start,goal):
                continue
            changed,work,length=find_route(sim,start,goal,(obstruction,))
            if changed is not None:
                return obstruction,work,length
    return None


def challenged_destination(sim,goal,origins,field):
    open_path,_,_=find_route(sim,origins[0],goal)
    if not open_path or len(open_path)<4:
        return None,'short_or_disconnected'
    challenge=block_on_path(sim,open_path,origins[0],goal)
    if challenge is None:
        return None,'no_alternative_under_blockage'
    obstruction,old_dynamic,old_dynamic_length=challenge
    detour,new_dynamic,new_dynamic_length=find_route(sim,origins[0],goal,(obstruction,),field)
    _,old_static,old_static_length=find_route(sim,origins[1],goal)
    direct,new_static,new_static_length=find_route(sim,origins[1],goal,field=field)
    old=old_dynamic+old_static
    new=new_dynamic+new_static
    if not detour or not direct:
        return None,'lost_route'
    if new>old*.80 or old-new<20 or new_dynamic>old_dynamic or new_static>old_static:
        return None,'below_search_reduction_threshold'
    if new_dynamic_length>old_dynamic_length+.001 or new_static_length>old_static_length+.001:
        return None,'route_grew'
    return dict(start=origins[0],second_start=origins[1],blocked=obstruction,goal=goal,
                old_dynamic_nodes=old_dynamic,new_dynamic_nodes=new_dynamic,
                old_static_nodes=old_static,new_static_nodes=new_static,
                old_dynamic_length=round(old_dynamic_length,6),new_dynamic_length=round(new_dynamic_length,6),
                old_static_length=round(old_static_length,6),new_static_length=round(new_static_length,6),
                saved_nodes=old-new),None


def write_result(output):
    output.mkdir(parents=True,exist_ok=True)
    library={}
    accepted=[]
    rejected=[]
    for index in range(1,11):
        config=read_json(ROOT/'scenarios'/'large'/f'large_{index:02}.json')
        config.update(use_goal_index=False, route_cache_size=0)
        sim=Simulator(config)
        nodes=sim.static_route_graph
        width,height=len(sim.grid[0]),len(sim.grid)
        fields={}
        randomizer=random.Random(74019+index)
        positions=list(nodes)
        randomizer.shuffle(positions)
        requested=[tuple(item['position']) for item in config['objects']]
        requested += [tuple(config['start']),tuple(config['destination'])]
        goals=dict.fromkeys((*requested,*positions))
        start=tuple(config['start'])
        for goal in goals:
            if goal==start or goal not in nodes:
                continue
            available=[p for p in positions if math.dist(p,goal)>=39 and math.dist(p,start)>=12]
            first=start if math.dist(start,goal)>=39 else available[0]
            second=next(p for p in available if p!=first and math.dist(first,p)>=10)
            field=make_field(nodes,goal,width,height)
            test,cause=challenged_destination(sim,goal,(first,second),field)
            if test is None:
                rejected.append(dict(track=config['task_id'],goal=goal,reason=cause))
                continue
            fields[f'{goal[0]},{goal[1]}']=encode(field)
            accepted.append(dict(round=len(accepted)+1,track=config['task_id'],**test))
            if len(fields)==GOALS_PER_TRACK:
                break
        if len(fields)!=GOALS_PER_TRACK:
            raise RuntimeError(f'{config["task_id"]}: only {len(fields)} useful updates')
        library[fingerprint(sim.grid,sim.margin_cells)]=fields
        print(f'{config["task_id"]}: {len(fields)} accepted, total {len(accepted)}',flush=True)
    assert len(accepted)==500 and len({(r['track'],r['goal']) for r in accepted})==500
    path=output/'goal_index.json'
    path.write_text(json.dumps(library,sort_keys=True,separators=(',',':'))+'\n',encoding='utf-8')
    with (output/'accepted.csv').open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=accepted[0])
        writer.writeheader()
        writer.writerows(accepted)
    (output/'rejected.json').write_text(json.dumps(rejected,indent=2)+'\n',encoding='utf-8')
    old=sum(r['old_dynamic_nodes']+r['old_static_nodes'] for r in accepted)
    new=sum(r['new_dynamic_nodes']+r['new_static_nodes'] for r in accepted)
    summary=dict(accepted=len(accepted),rejected=len(rejected),queries=2*len(accepted),
                 baseline_nodes=old,indexed_nodes=new,minimum_saved_nodes=min(r['saved_nodes'] for r in accepted),
                 relative_reduction=round((old-new)/old,6))
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    return summary


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,default=ROOT/'results'/'evaluation'/'track_iterations')
    args=parser.parse_args()
    print(write_result(args.out))


if __name__=='__main__':
    main()

