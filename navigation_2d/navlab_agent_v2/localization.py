"""Fuse calibrated range scans with observed odometry and issued motion commands."""
import math
from temporal_localization import ScanConsensus


class OdometryConsensus(ScanConsensus):
    def reset(self):
        super().reset()
        self.anchor = self.previous_encoder = None
        self.encoder = self.command_prediction = None

    def set_motion_observation(self, encoder, command_prediction):
        self.encoder = tuple(encoder)
        self.command_prediction = tuple(command_prediction)

    def observe(self, reading, estimate):
        candidates = self.compatible(reading)
        encoder, command = self.encoder, self.command_prediction
        if self.anchor is not None and self.previous_encoder is not None and encoder is not None:
            deltas = [a-b for a,b in zip(encoder,self.previous_encoder)]
            if all(math.isfinite(d) and abs(d-round(d)) < 1e-8 for d in deltas):
                predicted = tuple(p+round(d) for p,d in zip(self.anchor,deltas))
                if predicted == command and predicted in candidates:
                    self.pending, self.frames = None, 0
                    self.anchor, self.previous_encoder = predicted, encoder
                    return 'confirmed', predicted, len(candidates), 1, 1
            # A command/odometry disagreement or incompatible scan invalidates the prior.
            self.anchor = self.previous_encoder = None
            self.pending, self.frames = None, 0
        result = super().observe(reading, estimate)
        if result[0] == 'confirmed':
            self.anchor, self.previous_encoder = result[1], encoder
        return result
