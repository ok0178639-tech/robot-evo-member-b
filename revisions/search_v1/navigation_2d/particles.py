"""Lightweight grid particle ensemble with an effective sample-size monitor.

Used as an AMCL-style simulation. It does not run ROS AMCL.
"""
import math


class ParticleBank:
    def __init__(self,point,count=24):
        self.count=count
        self.reseed(point)

    def reseed(self,point):
        self.points=[point]*self.count
        self.weights=[1/self.count]*self.count

    def inject_degeneracy(self,dominance):
        other=(1-dominance)/(self.count-1)
        self.weights=[dominance]+[other]*(self.count-1)

    @property
    def effective_size(self):
        return 1/math.fsum(weight*weight for weight in self.weights)

