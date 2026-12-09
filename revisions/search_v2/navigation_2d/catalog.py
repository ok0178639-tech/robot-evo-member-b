"""Geometry catalogue for the virtual depth/outline sensor.

The classifier receives only observed numeric geometry. Class labels and
object identifiers are not input to inference.
"""
import math

OUTLINES = {
    'circle': (.99,.78,.03,.02), 'square': (.79,.98,.17,.83),
    'triangle': (.59,.51,.34,.79), 'rectangle': (.65,.95,.38,.53),
    'pentagon': (.86,.69,.21,.70), 'hexagon': (.90,.75,.12,.65),
    'octagon': (.94,.83,.09,.44), 'cross': (.42,.55,.52,.91),
    'star': (.32,.40,.64,.98), 'capsule': (.75,.87,.28,.15),
}
PROFILES = {
    'plate': (.08,.98,.98,.03), 'column': (.86,.98,.99,.05),
    'taper': (.78,.49,.76,.65), 'stepped': (.53,.54,.74,.31),
    'dome': (.48,.05,.82,.31), 'cone': (.82,.04,.51,.98),
    'waisted': (.67,.87,.40,.45), 'ramp': (.47,.47,.55,.86),
    'beveled': (.31,.78,.96,.56), 'ring': (.24,.92,.93,.94),
}
CATALOG = {f'{outline}_{profile}':shape+height for outline,shape in OUTLINES.items()
           for profile,height in PROFILES.items()}


def measure(label,rng,noise=.018):
    return tuple(round(max(0.,min(1.,v+rng.uniform(-noise,noise))),5) for v in CATALOG[label])


def recognize_reference(reading,threshold=.095,min_separation=.045):
    nearest=sorted((math.dist(reading,shape),label) for label,shape in CATALOG.items())[:2]
    (error,label),(second,_) = nearest
    if error>threshold or second-error<min_separation:
        return 'unknown',round(error,6)
    return label,round(error,6)


def _rank_two(reading,models):
    pairs=sorted((math.dist(reading,shape),label) for label,shape in models.items())[:2]
    return [(distance*distance,label) for distance,label in pairs]


def recognize(reading,threshold=.095,min_separation=.045):
    # The eight-dimensional error is the sum of two independent
    # four-dimensional errors. The runner-up differs on one axis.
    (outline,outline_name),(other_outline,_) = _rank_two(reading[:4],OUTLINES)
    (height,height_name),(other_height,_) = _rank_two(reading[4:],PROFILES)
    error=math.sqrt(outline+height)
    second=math.sqrt(min(other_outline+height,outline+other_height))
    if error>threshold or second-error<min_separation:
        return 'unknown',round(error,6)
    return f'{outline_name}_{height_name}',round(error,6)
