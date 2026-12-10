"""Policy-independent connected scenes with varying demand and station geometry."""
from copy import deepcopy
import math
import random
from search_benchmark import make_case
from sensors import scan


def reachable(grid,start):
    seen={tuple(start)}
    todo=[tuple(start)]
    while todo:
        x,y=todo.pop()
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            q=(x+dx,y+dy)
            if 0 <= q[1] < len(grid) and 0 <= q[0] < len(grid[0]) and grid[q[1]][q[0]]=='.' and q not in seen:
                seen.add(q); todo.append(q)
    return seen


def case(family,seed,layout,label,task_seed,guard=False):
    row=make_case(family,seed,layout,label,guard=guard)
    if guard:
        return row
    cfg=row['config']
    rng=random.Random(seed)
    protected={tuple(f['position']) for f in cfg['faults'] if 'position' in f}
    for attempt in range(200):
        grid=list(cfg['map'])
        cells=[(x,y) for y,r in enumerate(grid) for x,c in enumerate(r) if c=='.' and (x,y) not in protected]
        rng.shuffle(cells)
        for x,y in cells[:3]:
            grid[y]=grid[y][:x]+'#'+grid[y][x+1:]
        free=[(x,y) for y,r in enumerate(grid) for x,c in enumerate(r) if c=='.']
        if len(reachable(grid,free[0])) != len(free):
            continue
        blocked_grid=list(grid)
        for fault in cfg['faults']:
            if fault['type']=='path_blocked':
                x,y=fault['position']; blocked_grid[y]=blocked_grid[y][:x]+'#'+blocked_grid[y][x+1:]
        remaining=[q for q in free if blocked_grid[q[1]][q[0]]=='.']
        if len(reachable(blocked_grid,remaining[0])) != len(remaining):
            continue
        if family=='localization':
            # Feasibility criterion depends only on calibrated scan signatures,
            # not the performance of any candidate policy.
            sig={q:scan(grid,q,8) for q in free}
            robust=[q for q in free if all(max(abs(a-b) for a,b in zip(sig[q],sig[z]))>2 for z in free if z!=q)]
            if not robust:
                continue
        break
    else:
        raise ValueError('Unable to construct connected observable scene')
    cfg['map']=grid
    choices=[p for p in free if p not in protected]
    rng.shuffle(choices)
    cfg['start']=list(choices.pop())
    destinations=[p for p in choices if math.dist(p,cfg['start']) >= (3 if task_seed%2 else 1)]
    cfg['destination']=list(rng.choice(destinations))
    choices=[p for p in choices if list(p) != cfg['destination']]
    count=(1,3,5,3)[task_seed%4]
    categories=('box','bottle','tool')
    cfg['objects']=[dict(id=f'item_{i}',category=categories[i%3],position=list(choices[i])) for i in range(count)]
    cfg['work_areas']={'drop_station':[cfg['destination']]}
    cfg['grasp_failures']=3 if task_seed%3==0 else 0
    if family=='localization':
        cfg['faults'][0]['position']=list(rng.choice(robust))
    return row


def task(family,seed,label):
    def batch(name,offset,count,layout_offset):
        rows=[case(family,seed*1000+offset+i,(layout_offset+i)%6,f'{label}/{name}/{i}',seed) for i in range(count)]
        rows.append(case(family,seed*1000+offset+99,layout_offset,f'{label}/{name}/blackout',seed,guard=True))
        return rows
    return dict(task_id=label,family=family,development=dict(design=batch('design',0,6,0),
        validation=batch('validation',200,3,1)),test=batch('test',500,3,3))
