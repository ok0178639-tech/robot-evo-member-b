"""Build dense, winding 100 by 51 pressure tracks around curved corridor networks."""
import json
import math
import random
from pathlib import Path

from simulator import ROOT, Simulator

WIDTH, HEIGHT = 100, 51
COLS, ROWS = 10, 7
OBSTACLE_OUTLINES = {
    'rack': ('###','###'), 'crate': ('##','##'), 'post': ('#',),
    'round': ('.##.','####','####','.##.'), 'wedge': ('#..','##.','###'),
    'elbow': ('#..','#..','###'), 'cross': ('.#.','###','.#.'),
    'fork': ('#.#','#.#','###'), 'zigzag': ('##.','.##','..#'),
    'diamond': ('.#.','###','.#.'),
    'pallet': ('####','##..'), 'arch': ('###','#.#'),
}
TRACKS = (
    '密障连续 S 弯', '窄弯交织回廊', '错位单格折返门', '双环假障碍',
    '相向曲廊行人干扰', '错峰相似弯道', '长折返测距黑屏',
    '高密转向坐标中断', '弯道末端封闭', '遮挡区同色拒识',
)


def topology(rng,index):
    edges=[(n,n+1) for n in range(COLS*ROWS) if n%COLS!=COLS-1]
    edges += [(n,n+COLS) for n in range(COLS*(ROWS-1))]
    rng.shuffle(edges)
    groups=list(range(COLS*ROWS))
    required,extra=[],[]
    for a,b in edges:
        if groups[a]==groups[b]:
            extra.append((a,b))
        else:
            before=groups[b]
            groups=[groups[a] if tag==before else tag for tag in groups]
            required.append((a,b))
    return required+extra[:13+index%8]


def line_points(a,b,phase,amplitude):
    horizontal=abs(b[0]-a[0])>abs(b[1]-a[1])
    cells=[]
    for i in range(101):
        t=i/100
        offset=phase*amplitude*math.sin(2*math.pi*t)
        x,y=(round(a[0]+(b[0]-a[0])*t+(0 if horizontal else offset)),
             round(a[1]+(b[1]-a[1])*t+(offset if horizontal else 0)))
        if cells and cells[-1]!=(x,y) and cells[-1][0]!=x and cells[-1][1]!=y:
            previous=cells[-1]
            cells.append((x,previous[1]) if horizontal else (previous[0],y))
        if not cells or cells[-1]!=(x,y):
            cells.append((x,y))
    return cells


def footprint_models(grid,rng):
    free_for_models={(x,y) for y in range(1,HEIGHT-1) for x in range(1,WIDTH-1) if grid[y][x]=='#'}
    available=sorted(free_for_models)
    models=[]
    for repeat in range(30):
        order=[(kind,level) for kind in OBSTACLE_OUTLINES for level in ('low','high')]
        if repeat:
            rng.shuffle(order)
        for kind,level in order:
            mask=[(x,y) for y,row in enumerate(OBSTACLE_OUTLINES[kind])
                  for x,cell in enumerate(row) if cell=='#']
            for _ in range(170):
                x,y=rng.choice(available)
                footprint={(x+dx,y+dy) for dx,dy in mask}
                if not footprint<=free_for_models:
                    continue
                free_for_models-=footprint
                height=(.66 if level=='low' else .98)+rng.uniform(-.07,.07)
                models.append(dict(id=f'o{len(models)+1:03}',shape=kind,obstacle_class=f'{kind}_{level}',
                                   cells=sorted(footprint),height=round(height,3)))
                break
    assert len({item['obstacle_class'] for item in models})==24
    return models


def navigable_geometry(grid):
    heights=[0]*WIDTH
    largest=0
    axis=0
    for row in grid:
        previous,current=0,0
        for x,cell in enumerate(row):
            current=current+1 if cell=='.' else 0
            heights[x]=heights[x]+1 if cell=='.' else 0
            axis=max(axis,current,heights[x])
            # For a square ending on this cell, all last k columns need >= k consecutive rows.
            for size in range(1,min(heights[x],current)+1):
                if min(heights[x-size+1:x+1])>=size:
                    largest=max(largest,size)
    return largest,axis


def longest_clear_lines(grid):
    results=[]
    directions=((1,0),(0,1),(1,1),(1,-1))
    def open_cell(x,y):
        return 0<=x<WIDTH and 0<=y<HEIGHT and grid[y][x]=='.'
    for y,row in enumerate(grid):
        for x,cell in enumerate(row):
            if cell!='.':
                continue
            for dx,dy in directions:
                if open_cell(x-dx,y-dy):
                    continue
                run=[]
                a,b=x,y
                while open_cell(a,b):
                    run.append((a,b))
                    a+=dx
                    b+=dy
                if len(run)>8:
                    results.append(run)
    return sorted(results,key=lambda run:-len(run))


def add_chicanes(grid,stations,gates):
    protected=set(stations)|{gate['center'] for gate in gates}

    def connected():
        frontier=[stations[0]]
        visited=set(frontier)
        while frontier:
            x,y=frontier.pop()
            for nx,ny in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if 0<nx<WIDTH-1 and 0<ny<HEIGHT-1 and (nx,ny) not in visited and grid[ny][nx]=='.':
                    visited.add((nx,ny))
                    frontier.append((nx,ny))
        return all(p in visited for p in stations)

    def close_one(choices):
        for x,y in choices:
            if (x,y) in protected:
                continue
            grid[y][x]='#'
            if connected():
                return True
            grid[y][x]='.'
        return False

    for _ in range(600):
        lines=longest_clear_lines(grid)
        if not lines:
            break
        if not any(close_one(sorted(line,key=lambda p:math.dist(p,line[len(line)//2]))) for line in lines):
            break
    for y in range(1,HEIGHT-5):
        for x in range(1,WIDTH-5):
            square=[(a,b) for b in range(y,y+5) for a in range(x,x+5)]
            if all(grid[b][a]=='.' for a,b in square):
                close_one(sorted(square,key=lambda p:math.dist(p,(x+2,y+2))))
    return max((len(line) for line in longest_clear_lines(grid)),default=8)


def create(index):
    rng=random.Random(60379+index*1239)
    grid=[['#']*WIDTH for _ in range(HEIGHT)]
    points=[(5+col*9+rng.randint(-1,1),4+row*7+rng.randint(-1,1))
            for row in range(ROWS) for col in range(COLS)]
    links=topology(rng,index)
    gates=[]
    for number,(a,b) in enumerate(links):
        curve=line_points(points[a],points[b],rng.choice((-1,1)),rng.uniform(1.65,2.30))
        throat=len(curve)//2
        narrow=(number+index)%4==0
        for i,(x,y) in enumerate(curve):
            grid[y][x]='.'
            if not narrow or abs(i-throat)>2:
                for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
                    if 0<y+dy<HEIGHT-1 and 0<x+dx<WIDTH-1:
                        grid[y+dy][x+dx]='.'
        gates.append(dict(rooms=(a,b),center=curve[throat],width=1 if narrow else 3))
    for cx,cy in points:
        for x,y in ((cx,cy),(cx,cy+1),(cx+1,cy),(cx-1,cy),(cx,cy-1)):
            grid[y][x]='.'
    straight=add_chicanes(grid,points,gates)
    largest,axis=navigable_geometry(grid)
    assert largest<=4 and straight<=10, (index,largest,axis,straight)

    start_node=0 if index%2 else COLS-1
    goal_node=COLS*ROWS-1 if index%2 else COLS*(ROWS-1)
    start=points[start_node]
    drop=points[goal_node]
    pickup_nodes=(COLS*4+6,COLS*2+2,COLS*5+4) if index%2 else (COLS*4+3,COLS*2+6,COLS*5+1)
    pickups=[points[node] for node in pickup_nodes]
    obstacles=footprint_models(grid,rng)
    cfg=dict(task_id=f'large_{index:02}',display_name=TRACKS[index-1],map=[''.join(row) for row in grid],
             seed=2900+index,connectivity=8,shortcut_paths=True,rounded_paths=True,scan_directions=8,
             robot={'radius_m':.22},recognition_mode='vision',vision_obstacles=True,
             order='input',use_goal_index=True,inspect_unreachable=True,verify_costmap=True,max_navigation_steps=700,
             route_cache_size=32,adaptive_grasp=True,feedback_grasp=True,
             start=start,destination=drop,obstacle_models=obstacles,
             objects=[dict(id=f'{kind}_1',category=kind,position=point,rgb=[166,147,135])
                      for kind,point in zip(('box','bottle','tool'),pickups)],
             layout_meta=dict(rooms=COLS*ROWS,stations=points,gates=gates,
                              base_area_cells=510,largest_open_square=largest,max_axis_clear_run=axis,max_straight_grid_run=straight),
             faults=[])
    sim=Simulator(dict(cfg,use_goal_index=False,route_cache_size=0))
    route=sim.plan(start,pickups[0])
    assert route and all(sim.plan(start,goal) for goal in pickups+[drop])
    if index in (1,2,4,5,6):
        for candidate in route[max(3,len(route)//6):len(route)//2]:
            sim.known_blocked={candidate}
            if all(sim.plan(start,end) for end in pickups+[drop]):
                cfg['faults'].append(dict(type='path_blocked',step=1,position=candidate))
                break
        assert cfg['faults'],(index,'no replan test cell')
    if index==1:
        cfg['faults'] += [dict(type='lidar_dropout',step=12,duration=2)]
    elif index==2:
        cfg['faults'] += [dict(type='tf_delay',step=14,duration=2),dict(type='control_delay',step=39,duration=3)]
    elif index==3:
        cfg['faults'] += [dict(type='odom_drift',step=12,offset=2),dict(type='lidar_dropout',step=30,duration=1)]
    elif index==4:
        visible=next((start[0]+dx,start[1]+dy) for dx,dy in ((1,0),(-1,0),(0,1),(0,-1))
                     if sim.free((start[0]+dx,start[1]+dy)))
        cfg['faults'] += [dict(type='costmap_pollution',step=1,position=visible)]
    elif index==5:
        candidate=next((start[0]+x,start[1]+y) for x,y in ((1,0),(-1,0),(0,1),(0,-1))
                       if sim.free((start[0]+x,start[1]+y)))
        cfg['faults'] += [dict(type='pedestrian',step=1,position=candidate,velocity=(0,0),duration=3),
                          dict(type='lidar_dropout',step=22,duration=2)]
    elif index==6:
        cfg['faults'] += [dict(type='tf_jump',step=13,duration=2)]
    elif index==7:
        cfg['faults'] += [dict(type='lidar_blackout',step=41)]
    elif index==8:
        cfg['faults'] += [dict(type='tf_interrupt',step=37)]
    elif index==9:
        cfg['destination']=obstacles[-1]['cells'][0]
    else:
        cfg['objects'][0]['shape_features']=[.02,.02,.02]
    return cfg


def main():
    folder=ROOT/'scenarios'/'large'
    folder.mkdir(parents=True,exist_ok=True)
    for index in range(1,11):
        cfg=create(index)
        path=folder/f'{cfg["task_id"]}.json'
        path.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        print(cfg['task_id'],len(cfg['obstacle_models']),cfg['layout_meta']['largest_open_square'],
              cfg['layout_meta']['max_axis_clear_run'],flush=True)


if __name__=='__main__':
    main()

