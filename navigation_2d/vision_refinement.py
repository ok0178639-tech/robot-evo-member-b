"""Second-pass pixel matching for a dim or slightly shifted silhouette."""
from functools import lru_cache
from statistics import median

from pixel_vision import SIDE, VALIDATED, mask_bits, recognize, template_bank

BORDER = tuple(i for i in range(SIDE * SIDE)
               if i % SIDE in (0, SIDE - 1) or i // SIDE in (0, SIDE - 1))


def corrected_mask(image, floor, fraction):
    left = median(image[i * SIDE] for i in range(SIDE))
    right = median(image[(i + 1) * SIDE - 1] for i in range(SIDE))
    top = median(image[:SIDE])
    bottom = median(image[-SIDE:])
    origin = median((top, bottom, left, right))
    sx, sy = (right - left) / (SIDE - 1), (bottom - top) / (SIDE - 1)
    center = (SIDE - 1) / 2
    residual = [value - origin - sx * (i % SIDE - center) - sy * (i // SIDE - center)
                for i, value in enumerate(image)]
    edge_correction = median(residual[i] for i in BORDER)
    residual = [value - edge_correction for value in residual]
    ranked = sorted(residual)
    lower = -ranked[len(ranked) // 9]
    upper = ranked[-len(ranked) // 9]
    polarity = -1 if lower > upper else 1
    threshold = max(floor, max(lower, upper) * fraction)
    cells = {(i % SIDE, i // SIDE) for i, value in enumerate(residual)
             if polarity * value >= threshold}
    coherent = {(x, y) for x, y in cells
                if sum((x + dx, y + dy) in cells
                       for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))) >= 2}
    return mask_bits(coherent, True)


@lru_cache(maxsize=8)
def shift_models(obstacle, side, radius):
    variants = []
    for label, model in template_bank(obstacle, side, True):
        points = [(i % SIDE, i // SIDE) for i in range(SIDE * SIDE) if model >> i & 1]
        shapes = tuple(
            mask_bits({(x + dx, y + dy) for x, y in points}, False)
            for dx in range(-radius, radius + 1) for dy in range(-radius, radius + 1)
        )
        variants.append((label, shapes))
    return tuple(variants)


def ranks(masks, obstacle, radius, missing_weight):
    return tuple(sorted(
        (min((mask & ~shape).bit_count() + missing_weight * (shape & ~mask).bit_count()
             for shape in shapes), label)
        for label, shapes in shift_models(obstacle, view, radius)
    ) for view, mask in enumerate(masks))


def confident(ranking, limit, separation):
    if any(ranked[0][0] > limit or ranked[1][0] - ranked[0][0] < separation
           for ranked in ranking):
        return 'unknown'
    return '_'.join(ranked[0][1] for ranked in ranking)


def refine(images, obstacle, settings):
    floor, fraction, radius, missing_weight, limit, separation = settings
    masks = tuple(corrected_mask(image, floor, fraction) for image in images)
    return confident(ranks(masks, obstacle, radius, missing_weight), limit, separation)


# Selected on the pressure-trial training set and checked on two separate splits.
DEFAULT = (10, .55, 1, .75, 38, 6)


def recognize_with_refinement(images, obstacle=False):
    label = recognize(images, obstacle, VALIDATED)
    return refine(images, obstacle, DEFAULT) if label == 'unknown' else label
