"""Causal reference follower. No trajectory, goal, map or terrain data interfaces."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Feedback:
    x: float
    y: float
    yaw: float
    pitch: float


def limit(a, maximum):
    return min(max(a,-maximum),maximum)


class Controller:
    """One increment at a time. Local XY is relative to the original spawn, not the last sample."""
    def __init__(self, mode, heading):
        if mode not in ('clock','follow'):
            raise ValueError(mode)
        self.mode=mode
        self.x=self.y=0.
        self.yaw=heading
        self.busy=False

    def accept(self, distance, angle, previous):
        if self.busy or (distance==0.)==(angle==0.) or distance<0.:
            raise ValueError('an unfinished, mixed, empty, or reverse increment')
        self.distance=distance
        self.angle=angle
        self.yaw+=angle
        self.x+=math.cos(self.yaw)*distance*math.cos(previous.pitch)
        self.y+=math.sin(self.yaw)*distance*math.cos(previous.pitch)
        self.busy=True

    def errors(self, previous):
        dx=self.x-previous.x
        dy=self.y-previous.y
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        return c*dx+s*dy,-s*dx+c*dy,math.remainder(self.yaw-previous.yaw,math.tau)

    def command(self, previous):
        assert self.busy
        if self.mode=='clock':
            return 10.*self.distance,10.*self.angle
        forward,left,error=self.errors(previous)
        if self.angle:
            return 0.,limit(2.5*error,.35)
        return max(0.,limit(3.*forward,.2)),limit(2.5*error+2.*left,.35)

    def completed(self, observed):
        assert self.busy
        forward,_,error=self.errors(observed)
        if self.mode=='clock' or (abs(error)<=.015 if self.angle else forward<=.008):
            self.busy=False
            return True
        return False
