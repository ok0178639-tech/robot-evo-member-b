"""Immutable indexes for repeated observations on the same static map."""
from collections import defaultdict
from functools import lru_cache
import math
from types import MappingProxyType

from sensors import scan


@lru_cache(maxsize=24)
def scan_index(grid, directions):
    return RangeIndex(grid, directions)


class RangeIndex:
    def __init__(self, grid, directions):
        self.signatures = {}
        exact = defaultdict(list)
        buckets = [defaultdict(set) for _ in range(directions)]
        for y, row in enumerate(grid):
            for x, cell in enumerate(row):
                if cell == '#':
                    continue
                point = (x, y)
                reading = scan(grid, point, directions)
                self.signatures[point] = reading
                exact[reading].append(point)
                for axis, value in enumerate(reading):
                    buckets[axis][value].add(point)
        self.signatures = MappingProxyType(self.signatures)
        self.exact = dict(exact)
        self.buckets = tuple(dict(axis) for axis in buckets)

    def pool(self, reading, radius):
        """A necessary coordinate-wise bound, starting with the smallest sets."""
        if len(reading) != len(self.buckets):
            return set()
        intervals = []
        for value, buckets in zip(reading, self.buckets):
            # Only iterate occupied range buckets. The radius can exceed map size.
            visible = [items for observed, items in buckets.items() if abs(observed - value) <= radius]
            intervals.append((sum(map(len, visible)), visible))
        intervals.sort(key=lambda interval: interval[0])
        selected = None
        for _, visible in intervals:
            bucket = set().union(*visible)
            if selected is None:
                selected = bucket
            else:
                selected.intersection_update(bucket)
            if not selected:
                break
        return selected or set()

    def bounded(self, reading, radius):
        return {
            point for point in self.pool(reading, radius)
            if all(abs(a - b) <= radius for a, b in zip(reading, self.signatures[point]))
        }

    def approximate(self, reading, error_limit, separation):
        if not error_limit:
            return list(self.exact.get(reading, ()))
        separation = max(separation, 1e-8)
        radius = (error_limit + separation) * len(reading)
        scores = sorted(
            (sum(abs(a-b) for a,b in zip(reading, self.signatures[point])) / len(reading), point)
            for point in self.pool(reading, radius)
        )
        if not scores or scores[0][0] > error_limit:
            return []
        best = scores[0][0]
        return [point for error, point in scores if error - best < separation]


class ObstacleCameraIndex:
    """Nearby obstacle candidates in the scene's original deterministic order."""

    def __init__(self, objects, radius=5, bucket_size=4):
        self.objects = objects
        self.radius = radius
        self.bucket_size = bucket_size
        buckets = defaultdict(set)
        for order, model in enumerate(objects):
            for x, y in model['cells']:
                buckets[x // bucket_size, y // bucket_size].add(order)
        self.buckets = {key: tuple(values) for key, values in buckets.items()}

    def nearby(self, position, excluded):
        r, size = self.radius, self.bucket_size
        x, y = position
        buckets = (self.buckets.get((bx, by), ())
                   for bx in range((x-r)//size, (x+r)//size+1)
                   for by in range((y-r)//size, (y+r)//size+1))
        for index in sorted(set().union(*buckets)):
            model = self.objects[index]
            if model['id'] in excluded:
                continue
            closest = min(map(tuple, model['cells']), key=lambda cell: math.dist(position, cell))
            if math.dist(position, closest) <= r:
                yield model, closest
