"""Acoustic link between vehicles: range limit, travel time, bit rate and lost packets.

With a wind speed the range also depends on the noise of the sea, see breaking.acoustic_range.
"""
import heapq

import numpy as np

from .breaking import acoustic_range
from .entries import dice


class AcousticChannel:
    """A shared half-duplex underwater channel.

    Only one packet can be on the channel at a time. A packet sent while the channel is
    busy waits. The loss probability grows from loss at zero range to 1 at max_range.
    """

    def __init__(self, max_range=1000.0, bit_rate=500.0, loss=0.05, sound_speed=1500.0, seed=0, wind=None):
        if wind is not None:
            max_range = acoustic_range(max_range, wind)
        self.max_range, self.bit_rate, self.loss, self.c = max_range, bit_rate, loss, sound_speed
        self.rng = dice(seed, 30)
        self.free_at, self.count = 0.0, 0
        self.queue = []
        self.sent = self.lost = 0

    def loss_probability(self, distance):
        if distance >= self.max_range:
            return 1.0
        return self.loss + (1.0 - self.loss) * (distance / self.max_range) ** 4

    def send(self, t, source, target, message, size_bytes):
        """Send from one position to another. Returns the arrival time or None if it is lost."""
        distance = float(np.linalg.norm(np.asarray(target, float) - np.asarray(source, float)))
        start = max(t, self.free_at)
        self.free_at = start + 8.0 * size_bytes / self.bit_rate
        self.sent += 1
        if self.rng.random() < self.loss_probability(distance):
            self.lost += 1
            return None
        arrival = self.free_at + distance / self.c
        self.count += 1
        heapq.heappush(self.queue, (arrival, self.count, message))
        return arrival

    def receive(self, t):
        """Messages that have arrived by the time t, in the order of arrival."""
        out = []
        while self.queue and self.queue[0][0] <= t:
            out.append(heapq.heappop(self.queue)[2])
        return out
