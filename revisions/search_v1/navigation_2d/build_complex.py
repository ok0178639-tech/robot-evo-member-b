"""Build ten deterministic traffic maps from distinct layout parameters."""
import json
import math
import random
from pathlib import Path

from simulator import ROOT, Simulator

WIDTH, HEIGHT = 30, 17
START, DROP = (2,2), (27,14)
OBJECTS = [(5,3),(24,3),(4,13)]
NAMES = ('密集货架','镜像岔路','窄桥环道','相似设备群','三路汇流',
         '错列仓储','密集检修区','交错出入口','封闭终点区','同色识别区')
SHOWCASE = ('cabinet','cylinder','wedge','l_wall','pillar','crate')


def shape_cells(x,y,kind):
    offsets={
        'cabinet':[(0,0),(0,1),(1,0),(1,1),(0,2),(1,2)],
        'cylinder':[(0,0),(0,1),(1,0),(1,1)],
        'wedge':[(0,0),(0,1),(1,1)],
        'l_wall':[(0,0),(0,1),(0,2),(1,2)],
        'pillar':[(0,0)],
        'crate':[(0,0),(1,0)],
    }
    return [(x+dx,y+dy) for dx,dy in offsets[kind]]


def configuration(index):
    rng=random.Random(11421+63*index)
    grid=[['#' if x in (0,WIDTH-1) or y in (0,HEIGHT-1) else '.'
           for x in range(WIDTH)] for y in range(HEIGHT)]
    features=[]
    protected={START,DROP,*OBJECTS,(2,4),(2,3),(3,2)}
    columns=(7+index%3,14+index%2,21+index%3)
    gaps=[[(3+index+j*2)%8+2,(10+index*2+j)%5+10] for j in range(3)]
    for j,x in enumerate(columns):
        for y in range(2,HEIGHT-2):
            if not any(abs(y-gap)<=1 for gap in gaps[j]) and (x,y) not in protected:
                grid[y][x]='#'

    def base():
        return dict(task_id=f'complex_{index:02}', display_name=NAMES[index-1],
                    map=[''.join(row) for row in grid], seed=index*13,
                    start=list(START), destination=list(DROP), scan_directions=8,
                    connectivity=8, shortcut_paths=True, rounded_paths=True,
                    recognition_mode='shape_color', robot={'radius_m':.20},
                    obstacle_models=features.copy(),
                    objects=[dict(id=f'{kind}_1',category=kind,position=list(pos),rgb=[166,147,135])
                             for kind,pos in zip(('box','bottle','tool'),OBJECTS)],
                    faults=[])

    def connected():
        sim=Simulator(base())
        return all(sim.plan(START,goal) for goal in (DROP,*OBJECTS))

    # Every accepted placement preserves reachability. The offset, wall gaps,
    # local formations, and model shapes vary independently per scene.
    for attempt in range(190):
        if len(features)>=17:
            break
        kind=SHOWCASE[(attempt+index)%len(SHOWCASE)]
        x,y=rng.randrange(2,WIDTH-3),rng.randrange(2,HEIGHT-3)
        cells=shape_cells(x,y,kind)
        if any(not (1<=a<WIDTH-1 and 1<=b<HEIGHT-1) or grid[b][a]!='.' or (a,b) in protected
               for a,b in cells):
            continue
        for a,b in cells:
            grid[b][a]='#'
        if not connected():
            for a,b in cells:
                grid[b][a]='.'
            continue
        features.append(dict(id=f'{kind}_{len(features)+1:02}',shape=kind,cells=cells,
                             height=round(rng.uniform(.45,1.35),2)))
    if len(features)<12:
        raise RuntimeError('fixture does not contain enough models')
    cfg=base()
    if index==1:
        cfg['faults']=[dict(type='lidar_dropout',step=5,duration=2)]
    elif index==2:
        cfg['faults']=[dict(type='tf_delay',step=8,duration=2)]
    elif index==3:
        cfg.update(scan_noise_cells=1,scan_error_bound=1,scan_confirmation_budget=10)
        cfg['faults']=[dict(type='odom_drift',step=10,offset=2)]
    elif index==4:
        cfg['faults']=[dict(type='costmap_pollution',step=1,position=[3,2])]
    elif index==5:
        cfg['faults']=[dict(type='pedestrian',step=1,position=[2,4],duration=3)]
    elif index==6:
        sim=Simulator(cfg)
        pickup=OBJECTS[0]
        route=sim.plan(START,pickup)
        for candidate in route[1:-1]:
            if candidate in protected:
                continue
            sim.known_blocked.add(candidate)
            if sim.plan(START,pickup):
                cfg['faults']=[dict(type='path_blocked',step=1,position=candidate)]
                break
            sim.known_blocked.clear()
    elif index==7:
        cfg['faults']=[dict(type='lidar_blackout',step=8)]
    elif index==8:
        cfg['faults']=[dict(type='tf_interrupt',step=9)]
    elif index==9:
        cfg['destination']=list(features[-1]['cells'][0])
    elif index==10:
        cfg['objects'][0]['shape_features']=[.02,.02,.02]
    return cfg


def main():
    directory=ROOT/'scenarios'/'complex'
    directory.mkdir(parents=True,exist_ok=True)
    for index in range(1,11):
        cfg=configuration(index)
        (directory/f'{cfg["task_id"]}.json').write_text(
            json.dumps(cfg,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print('Built 10 distinct, connected-layout configurations')


if __name__=='__main__':
    main()

