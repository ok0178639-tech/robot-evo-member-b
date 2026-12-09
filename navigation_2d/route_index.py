"""Static destination fields for faster safe search on known maps."""
from array import array
from base64 import b64decode, b64encode
from collections import OrderedDict
from functools import lru_cache
import hashlib
import heapq
import json
import math
import sys

from model import swept_cells

NEIGHBORS=((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))
UNREACHABLE=0xffffffff


def fingerprint(grid,margin):
    key=f'{margin:.8f}\n'+'\n'.join(grid)
    return hashlib.sha256(key.encode()).hexdigest()


@lru_cache(maxsize=20)
def make_graph(grid,margin):
    free={(x,y) for y,row in enumerate(grid) for x,cell in enumerate(row) if cell=='.'}
    graph={}
    for point in sorted(free):
        edges=[]
        for dx,dy in NEIGHBORS:
            n=(point[0]+dx,point[1]+dy)
            if n not in free:
                continue
            cells=swept_cells(point,n,margin)
            if all(cell in free for cell in cells):
                edges.append((n,math.hypot(dx,dy),cells))
        graph[point]=tuple(edges)
    return graph


def make_field(graph,goal,width,height):
    costs={goal:0.}
    queue=[(0.,goal)]
    while queue:
        cost,p=heapq.heappop(queue)
        if cost!=costs[p]:
            continue
        for point,delta,_ in graph[p]:
            total=cost+delta
            if total<costs.get(point,math.inf):
                costs[point]=total
                heapq.heappush(queue,(total,point))
    encoded=array('I',[UNREACHABLE])*(width*height)
    for (x,y),distance in costs.items():
        encoded[y*width+x]=math.floor(max(0.,distance-1e-8)*1000)
    return encoded


def encode(field):
    field=array('I',field)
    if sys.byteorder!='little':
        field.byteswap()
    return b64encode(field.tobytes()).decode('ascii')


def decode(raw):
    value=array('I')
    value.frombytes(b64decode(raw,validate=True))
    if sys.byteorder!='little':
        value.byteswap()
    return value


@lru_cache(maxsize=3)
def catalog(path):
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding='utf-8'))


def collect(path,grid,margin):
    group=catalog(path).get(fingerprint(grid,margin),{})
    width=len(grid[0])
    fields={tuple(map(int,key.split(','))):decode(value) for key,value in group.items()}
    if any(len(field)!=width*len(grid) for field in fields.values()):
        raise ValueError('destination field size mismatch')
    return fields


def estimate(field,point,width):
    stored=field[point[1]*width+point[0]]
    return stored*.001 if stored!=UNREACHABLE else 0.



class CertifiedRoutes:
    """Reuse a shortest route only when its edges survive every new blocker."""
    def __init__(self, capacity):
        self.capacity = capacity
        self.entries = OrderedDict()
        self.hits = 0

    def get(self, key, occupancy):
        entry = self.entries.get(key)
        if entry is None:
            return None
        path, blockers, footprint = entry
        if not blockers.issubset(occupancy) or not footprint.isdisjoint(occupancy):
            return None
        self.entries.move_to_end(key)
        self.hits += 1
        return list(path)

    def remember(self, key, path, occupancy, segment_cells):
        footprint = frozenset(cell for a, b in zip(path, path[1:]) for cell in segment_cells(a, b))
        self.entries[key] = tuple(path), frozenset(occupancy), footprint
        self.entries.move_to_end(key)
        if len(self.entries) > self.capacity:
            self.entries.popitem(last=False)
