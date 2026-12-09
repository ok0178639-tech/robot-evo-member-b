"""Bounded-error scan matching with a stationary multi-frame confirmation window."""
from perception_index import scan_index


class ScanConsensus:
    """All surviving positions must explain every scan within calibration error."""

    def __init__(self, grid, directions, error_bound, budget):
        self.index = scan_index(tuple(grid), directions)
        self.signatures = self.index.signatures
        self.error_bound = error_bound
        self.budget = budget
        self.reset()

    def reset(self):
        self.pending = None
        self.frames = 0

    def compatible(self, reading):
        return self.index.bounded(reading, self.error_bound)

    def observe(self, reading, estimate):
        """Return (verdict, position, raw_count, window_count, frames)."""
        candidates = self.compatible(reading)
        fused = candidates if self.pending is None else self.pending & candidates
        frames = self.frames + 1
        if len(fused) == 1:
            point = next(iter(fused))
            # A changed estimate requires a second scan at rest. An unchanged,
            # uniquely supported estimate can advance without an extra stop.
            if point == estimate or frames >= 2:
                self.reset()
                return 'confirmed', point, len(candidates), 1, frames
        if not fused or frames >= self.budget:
            self.reset()
            return 'inconsistent' if not fused else 'ambiguous', None, len(candidates), len(fused), frames
        self.pending = fused
        self.frames = frames
        return 'wait', None, len(candidates), len(fused), frames

