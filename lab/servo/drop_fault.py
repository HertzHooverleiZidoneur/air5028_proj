"""Plant-side fault injector; no callback or flag is exposed to recovery policy.

A temporary actuator command override releases the supply gripper during tool
transport. Tool position/velocity, collision, gravity and friction are untouched.
"""
import numpy as np


class ReleaseFault:
    def __init__(self, seed, enabled=True, delay=None):
        rng = np.random.default_rng(seed+8528)
        self.delay = float(rng.uniform(.48, .78)) if delay is None else delay
        self.duration = .72
        self.enabled = enabled
        self.started = None
        self.released = False
        self.finished = False
        self.events = []

    def update(self, time, phase, ctrl, actuator):
        if not self.enabled or self.finished:
            return
        if self.started is None and phase == 'monitored tool transport':
            self.started = time
        if self.started is None or time < self.started+self.delay:
            return
        if not self.released:
            self.saved = float(ctrl[actuator])
            self.released = True
            self.events.append(dict(event='ACTUATOR_RELEASE', sim_s=time, duration_s=self.duration))
        if time < self.started+self.delay+self.duration:
            ctrl[actuator] = 0.
        else:
            ctrl[actuator] = self.saved
            self.finished = True
            self.events.append(dict(event='ACTUATOR_RESTORED', sim_s=time))
