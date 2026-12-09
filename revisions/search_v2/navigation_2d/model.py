"""Grid geometry and a deterministic colour-marker sensor."""
import math
from bisect import bisect_left
from catalog import CATALOG, measure, recognize

SHAPE_PROFILES = {
    'box': (.68,.62,.18),
    'bottle': (.32,.86,.91),
    'tool': (.89,.31,.46),
}


def classify_marker(rgb, measured_shape):
    ranked=sorted((math.dist(measured_shape,profile) +
                   .16*math.dist(rgb,PALETTE[category])/441.7,category)
                  for category,profile in SHAPE_PROFILES.items())
    distance,category=ranked[0]
    if distance>.23 or ranked[1][0]-distance<.12:
        return 'unknown',round(distance,4)
    return category,round(distance,4)


PALETTE = {'box': (204, 110, 54), 'bottle': (58, 158, 207), 'tool': (136, 93, 179)}


def read_markers(items,center,free,rng,use_shape=False,target_id=None,sensor_range=3,
                 geometry_noise=.018,match_threshold=.095):
    visible = []
    candidates=(items[target_id],) if target_id in items else items.values() if target_id is None else ()
    for item in candidates:
        x, y = item['position']
        dx, dy = x-center[0], y-center[1]
        if item['state']!='available':
            continue
        if use_shape:
            if math.hypot(dx,dy)>sensor_range or any(not free(cell) for cell in swept_cells(center,(x,y),0)):
                continue
        else:
            # Legacy four-direction colour sensor.
            distance=abs(dx)+abs(dy)
            if dx*dy or distance>2:
                continue
            sx,sy=(dx>0)-(dx<0),(dy>0)-(dy<0)
            if any(not free((center[0]+sx*k,center[1]+sy*k)) for k in range(1,distance+1)):
                continue
        color = item.get('rgb', PALETTE.get(item['category'], (15,15,15)))
        rgb = tuple(max(0, min(255, channel+rng.randint(-3,3))) for channel in color)
        cls = min(PALETTE, key=lambda key: math.dist(PALETTE[key], rgb))
        reading=dict(id=item['id'],position=[x,y],rgb=rgb,
                     category=cls if math.dist(PALETTE[cls],rgb)<32 else 'unknown')
        if item['category'] in CATALOG:
            vector=measure(item['category'],rng,geometry_noise)
            reading['category'],reading['match_distance']=recognize(vector,match_threshold)
            reading['measured_shape']=vector
        elif use_shape:
            profile=item.get('shape_features',SHAPE_PROFILES.get(item['category'],(0,0,0)))
            vector=tuple(round(max(0,min(1,value+rng.uniform(-.025,.025))),4) for value in profile)
            reading['category'],reading['match_distance']=classify_marker(rgb,vector)
            reading['measured_shape']=vector
        visible.append(reading)
    return visible


class WallIndex:
    """Find the exact nearest occupied unit square using sorted columns per row."""

    def __init__(self,grid):
        self.rows=tuple((y,tuple(x for x,cell in enumerate(row) if cell=='#'))
                        for y,row in enumerate(grid) if '#' in row)

    @staticmethod
    def nearest_column(columns,x):
        index=bisect_left(columns,x)
        return min(abs(x-columns[i]) for i in range(max(0,index-1),min(len(columns),index+1)))

    def edge_distance(self,position):
        x,y=position
        best=1000000.
        for row,columns in self.rows:
            dy=max(abs(y-row)-.5,0.)
            if dy>=best:
                continue
            dx=max(self.nearest_column(columns,x)-.5,0.)
            best=min(best,math.hypot(dx,dy))
        return best

    def manhattan(self,position):
        x,y=position
        return min((abs(y-row)+self.nearest_column(columns,x) for row,columns in self.rows),default=None)


def clearance(pos, walls, blocks, person, cell_size, radius):
    # Walls and blocks occupy closed unit squares; pedestrians have radius 0.25 cell.
    def square(p):
        return math.hypot(max(abs(p[0]-pos[0])-.5,0), max(abs(p[1]-pos[1])-.5,0))
    distances = [walls.edge_distance(pos)] if isinstance(walls,WallIndex) else [square(p) for p in walls]
    distances.extend(square(p) for p in blocks)
    if person is not None:
        distances.append(math.dist(pos,person)-.25)
    return max(0., min(distances,default=1000000)*cell_size-radius)


def segment_box_hit(start, end, center, half_extent):
    """Test a segment against an axis-aligned square using the slab method."""
    enter, leave = 0., 1.
    for origin, destination, cell in zip(start, end, center):
        low, high = cell-half_extent, cell+half_extent
        delta = destination-origin
        if not delta:
            if not low <= origin <= high:
                return False
            continue
        first, last = sorted(((low-origin)/delta, (high-origin)/delta))
        enter, leave = max(enter, first), min(leave, last)
        if enter > leave:
            return False
    return True


def swept_cells(start, end, margin):
    """Conservative grid footprint of a disc moved along a straight segment."""
    half = .5 + margin
    x0, x1 = sorted((start[0],end[0]))
    y0, y1 = sorted((start[1],end[1]))
    cells = [(x,y) for y in range(math.ceil(y0-half),math.floor(y1+half)+1)
             for x in range(math.ceil(x0-half),math.floor(x1+half)+1)
             if (x,y)!=start and segment_box_hit(start,end,(x,y),half)]
    return tuple(cells)


def point_segment_distance(point, start, end):
    direction = end[0]-start[0], end[1]-start[1]
    squared_length = sum(value*value for value in direction)
    if not squared_length:
        return math.dist(point,start)
    fraction = sum((p-a)*v for p,a,v in zip(point,start,direction))/squared_length
    closest = tuple(a+max(0.,min(1.,fraction))*v for a,v in zip(start,direction))
    return math.dist(point,closest)
