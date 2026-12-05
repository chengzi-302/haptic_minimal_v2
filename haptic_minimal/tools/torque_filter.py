"""Causal smoothing for the displayed torque samples."""

from collections import deque
from math import exp, isfinite, pi
from statistics import median


class TorqueFilter:
    def __init__(self, sample_hz, cutoff_hz=15):
        self.decay = -2 * pi * cutoff_hz
        self.alpha = 1 - exp(self.decay / sample_hz)
        self.window = deque(maxlen=3)
        self.value = None

    def reset(self):
        self.window.clear()
        self.value = None

    def update(self, torque, period_s=None):
        if not isfinite(torque):
            self.reset()
            return float("nan")
        self.window.append(torque)
        sample = median(self.window)
        if self.value is None:
            self.value = sample
        else:
            alpha = self.alpha if period_s is None else 1 - exp(self.decay * period_s)
            self.value += alpha * (sample - self.value)
        return self.value
