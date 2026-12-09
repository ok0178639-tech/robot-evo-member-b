"""Tangent circular fillets and conservative swept-disc checks."""
import math

from model import swept_cells


def line(start, end):
    return dict(kind='line', start=start, end=end, length=math.dist(start, end))


def arc(start, end, center, sweep):
    radius=math.dist(start,center)
    return dict(kind='arc',start=start,end=end,center=center,sweep=sweep,radius=radius,
                length=radius*abs(sweep))


def rotate(point, center, angle):
    x, y = point[0]-center[0], point[1]-center[1]
    c, s = math.cos(angle), math.sin(angle)
    return x*c-y*s+center[0], x*s+y*c+center[1]


def sample(piece, fraction):
    a, b = piece['start'], piece['end']
    if piece['kind']=='arc':
        point = rotate(a, piece['center'], piece['sweep']*fraction)
        sign = math.copysign(1, piece['sweep'])
        dx, dy = point[0]-piece['center'][0], point[1]-piece['center'][1]
        heading = math.atan2(sign*dx, -sign*dy)
    else:
        point = tuple(x+(y-x)*fraction for x,y in zip(a,b))
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
    return (a if fraction==0 else b if fraction==1 else point), heading


def samples(pieces, spacing=.05):
    for piece in pieces:
        steps=max(1,math.ceil(piece['length']/spacing))
        for i in range(steps+1):
            yield sample(piece,i/steps)


def footprint(pieces, margin):
    """Approximate arcs by chords, adding their exact sagitta to the padding."""
    cells=set()
    for piece in pieces:
        points=[piece['start'],piece['end']]
        extra=0.
        if piece['kind']=='arc':
            parts=max(1,math.ceil(abs(piece['sweep'])/.12))
            points=[sample(piece,k/parts)[0] for k in range(parts+1)]
            extra=math.dist(piece['center'],piece['start'])*(1-math.cos(piece['sweep']/(2*parts)))
        for start,end in zip(points,points[1:]):
            cells.update(swept_cells(start,end,margin+extra))
            if all(v==round(v) for v in start):
                cells.add(tuple(map(round,start)))
    return sorted(cells)


def fillet(a,b,c,limit):
    incoming, outgoing = math.dist(a,b), math.dist(b,c)
    u=tuple((q-p)/incoming for p,q in zip(a,b))
    v=tuple((q-p)/outgoing for p,q in zip(b,c))
    sweep=math.atan2(u[0]*v[1]-u[1]*v[0], sum(x*y for x,y in zip(u,v)))
    if abs(sweep)<.04 or abs(sweep)>math.pi-.10:
        return None
    # The midpoint offset stays inside the waypoint cell. The cap on each
    # adjacent edge leaves space between consecutive fillets.
    cut=min(limit,.43,.44*incoming,.44*outgoing)
    radius=cut/math.tan(abs(sweep)/2)
    if radius<.12:
        return None
    start=tuple(p-cut*d for p,d in zip(b,u))
    end=tuple(p+cut*d for p,d in zip(b,v))
    direction=math.copysign(1,sweep)
    center=(start[0]-direction*radius*u[1],start[1]+direction*radius*u[0])
    middle=rotate(start,center,sweep/2)
    return arc(start,middle,center,sweep/2),arc(middle,end,center,sweep/2)


def commands(route, physical_start, known_free, margin):
    """Return one list of motion primitives per grid-sensor checkpoint."""
    corners=[None]*len(route)
    for i in range(1,len(route)-1):
        a,b,c=route[i-1:i+2]
        maximum=min(.43,.44*math.dist(a,b),.44*math.dist(b,c))
        wide=fillet(a,b,c,maximum)
        if wide is None:
            continue
        if all(known_free(p) for p in footprint(wide,margin)):
            corners[i]=wide
            continue
        # Probe decreasing radii, then refine the largest verified interval.
        upper=maximum
        for scale in (.80,.64,.48,.32):
            lower=maximum*scale
            narrow=fillet(a,b,c,lower)
            if narrow and all(known_free(p) for p in footprint(narrow,margin)):
                for _ in range(7):
                    middle=(lower+upper)/2
                    candidate=fillet(a,b,c,middle)
                    if candidate and all(known_free(p) for p in footprint(candidate,margin)):
                        lower,narrow=middle,candidate
                    else:
                        upper=middle
                corners[i]=narrow
                break
            upper=lower
    result=[]
    for i in range(len(route)-1):
        pieces=[]
        previous,next_turn=corners[i],corners[i+1]
        start=previous[1]['end'] if previous else route[i]
        if previous:
            pieces.append(previous[1])
        if i==0 and math.dist(physical_start,start)>1e-9:
            pieces.append(line(physical_start,start))
        end=next_turn[0]['start'] if next_turn else route[i+1]
        connector=line(start,end)
        if connector['length']>1e-9:
            pieces.append(connector)
        if next_turn:
            pieces.append(next_turn[0])
        result.append(pieces)
    return result


def translate(pieces, shift):
    return [dict(piece,**{key:tuple(a+b for a,b in zip(piece[key],shift))
                         for key in ('start','end','center') if key in piece})
            for piece in pieces]

