"""Synthetic grayscale camera and pixel-only recognition for simulator models."""
from functools import lru_cache
import math
import random

from catalog import OUTLINES, PROFILES

SIDE=24
VALIDATED={'adaptive':True,'center':True,'clean':True,'floor':16,'limit':56,'separation':5}
TARGETS={'box':'square_column','bottle':'circle_waisted','tool':'capsule_plate'}
OBSTACLE_OUTLINES=('rack','crate','post','round','wedge','elbow','cross','fork','zigzag','diamond','pallet','arch')


def polygon_contains(x,y,vertices):
    inside=False
    for (a,b),(c,d) in zip(vertices,(*vertices[1:],vertices[0])):
        if (b>y)!=(d>y) and x<(c-a)*(y-b)/(d-b)+a:
            inside=not inside
    return inside


def outline(x,y,shape):
    if shape=='circle':
        return x*x+y*y<.68**2
    if shape=='square':
        return max(abs(x),abs(y))<.62
    if shape=='rectangle':
        return abs(x)<.73 and abs(y)<.43
    if shape=='cross':
        return (abs(x)<.22 and abs(y)<.70) or (abs(y)<.22 and abs(x)<.70)
    if shape=='capsule':
        return max(abs(x)-.35,0)**2+y*y<.34**2
    vertices={'triangle':3,'pentagon':5,'hexagon':6,'octagon':8,'star':10}.get(shape)
    if vertices is None:
        return abs(x+y)<.14 and abs(x-y)<1.19
    points=tuple((r*math.sin(i*2*math.pi/vertices),-r*math.cos(i*2*math.pi/vertices))
                 for i in range(vertices) for r in (.35 if shape=='star' and i%2 else .75,))
    return polygon_contains(x,y,points)


def elevation(x,y,kind):
    if kind=='plate':
        return abs(x)<.72 and abs(y)<.18
    if kind=='column':
        return abs(x)<.48 and abs(y)<.72
    if kind=='taper':
        return abs(y)<.67 and abs(x)<.38+.23*y
    if kind=='stepped':
        return abs(y)<.55 and abs(x)<(.62 if y>0 else .30)
    if kind=='dome':
        return 0<=y+.45<.9 and x*x+(y+.45)**2<.75**2
    if kind=='cone':
        return -.72<y<.68 and abs(x)<(.72+y)*.46
    if kind=='waisted':
        return abs(y)<.68 and abs(x)<.25+.91*y*y
    if kind=='ramp':
        return -.55<y<.61 and -.62<x<.65 and y> .67*x-.39
    if kind=='beveled':
        return abs(y)<.43 and abs(x)<.66-.38*abs(y)
    if kind=='ring':
        r=x*x+y*y
        return .24**2<r<.65**2
    if kind in ('low','high'):
        return abs(x)<.57 and abs(y)<(.26 if kind=='low' else .54)
    return abs(x-y)<.12 and max(abs(x),abs(y))<.7


def obstacle_outline(x,y,kind):
    ax,ay=abs(x),abs(y)
    if kind=='rack': return ax<.77 and ay<.35 and (ay>.17 or ax>.57)
    if kind=='crate': return max(ax,ay)<.64
    if kind=='post': return max(ax,ay)<.28
    if kind=='round': return x*x+y*y<.63**2
    if kind=='wedge': return ax<.66 and ay<.61 and x+y>.01
    if kind=='elbow': return ax<.64 and ay<.65 and (x<-.20 or y>.21)
    if kind=='cross': return outline(x,y,'cross')
    if kind=='fork': return ax<.67 and ay<.65 and (ax>.27 or y>.22)
    if kind=='zigzag': return abs(x-y*.56)<.27 and ay<.68
    if kind=='diamond': return ax+ay<.86
    if kind=='pallet': return ax<.70 and ay<.47 and (x<.22 or y>-.03)
    return ax<.63 and ay<.59 and (ay<.15 or (y<0 and ax>.30))


@lru_cache(maxsize=None)
def geometry(name,side,obstacle):
    function=elevation if side else obstacle_outline if obstacle else outline
    return tuple(function((x+.5)*2/SIDE-1,(y+.5)*2/SIDE-1,name)
                 for y in range(SIDE) for x in range(SIDE))


def camera(label,seed,obstacle=False,conditions='stress'):
    """Render actual grayscale images. Label selects the geometry only here."""
    if label=='unknown':
        top,side='unknown','unknown'
    else:
        top,side=TARGETS.get(label,label).split('_',1)
    randomizer=random.Random(seed)
    images=[]
    for view,name in enumerate((top,side)):
        mask=geometry(name,view,obstacle)
        base=randomizer.randint(52,194)
        contrast=randomizer.choice((-1,1))*randomizer.randint(22,72)
        dx=randomizer.randint(-2,2) if conditions!='clean' else 0
        dy=randomizer.randint(-2,2) if conditions!='clean' else 0
        noise=10 if conditions in ('stress','occluded') else 2
        cover=randomizer.randint(6,14)
        pixels=[]
        for y in range(SIDE):
            for x in range(SIDE):
                u,v=x-dx,y-dy
                on=0<=u<SIDE and 0<=v<SIDE and mask[v*SIDE+u]
                if conditions=='occluded' and cover<=x<cover+3 and 7<=y<16:
                    on=False
                lighting=(x+y-SIDE)//4
                pixel=base+contrast*on+lighting+randomizer.randint(-noise,noise)
                if conditions=='stress' and randomizer.random()<.012:
                    pixel+=randomizer.choice((-25,25))
                pixels.append(max(0,min(255,pixel)))
        images.append(bytes(pixels))
    return tuple(images)


def mask_bits(cells,center):
    if not cells:
        return 0
    dx=dy=0
    if center:
        xs,ys=zip(*cells)
        dx=(SIDE-1-min(xs)-max(xs))//2
        dy=(SIDE-1-min(ys)-max(ys))//2
    return sum(1<<((y+dy)*SIDE+x+dx) for x,y in cells if 0<=x+dx<SIDE and 0<=y+dy<SIDE)


@lru_cache(maxsize=16)
def template_bank(obstacle,side,center):
    names=(('low','high') if side else OBSTACLE_OUTLINES) if obstacle else (PROFILES if side else OUTLINES)
    return tuple((name,mask_bits({(i%SIDE,i//SIDE) for i,value in enumerate(geometry(name,side,obstacle)) if value},center))
                 for name in names)


def segment(image,adaptive,floor,center,clean,fraction=.50):
    if adaptive:
        edge=[image[i] for i in range(len(image)) if i%SIDE in (0,SIDE-1) or i//SIDE in (0,SIDE-1)]
        background=sorted(edge)[len(edge)//2]
        differences=[abs(v-background) for v in image]
        threshold=max(floor,sorted(differences)[int(.88*len(differences))]*fraction)
        cells={(i%SIDE,i//SIDE) for i,v in enumerate(differences) if v>=threshold}
    else:
        cells={(i%SIDE,i//SIDE) for i,v in enumerate(image) if v>127}
    if clean:
        cells={(x,y) for x,y in cells if sum((x+dx,y+dy) in cells
                  for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)))>=2}
    return mask_bits(cells,center)


def prepare(images,settings=None):
    if settings is None:
        settings={}
    return tuple(segment(image,settings.get('adaptive',True),settings.get('floor',13),
                         settings.get('center',True),settings.get('clean',True),settings.get('fraction',.50)) for image in images)


def classify_masks(masks,obstacle=False,settings=None):
    if settings is None:
        settings={}
    names=[]
    for view,mask in enumerate(masks):
        ranks=sorted(((mask^model).bit_count(),name)
                     for name,model in template_bank(obstacle,view,settings.get('center',True)))
        error,name=ranks[0]
        runner=ranks[1][0]
        if error>settings.get('limit',56) or runner-error<settings.get('separation',5):
            return 'unknown'
        names.append(name)
    return '_'.join(names)


def recognize(images,obstacle=False,settings=None):
    return classify_masks(prepare(images,settings),obstacle,settings)

