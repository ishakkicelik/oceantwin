"""Messages between vehicles, over radio or by sound: turns to speak, time in the air, range and loss."""
import heapq

import numpy as np

from .breaking import acoustic_range
from .entries import check, dice

LINKS = {
    # slot: time between two senders in s; loss: probability at short range
    'acoustic': {'slot': 1.0, 'speed': 1500.0, 'bit_rate': 480.0, 'size_bytes': 32, 'max_range': 1000.0, 'loss': 0.05},
    'radio': {'slot': 0.02, 'speed': 3e8, 'bit_rate': 2.5e5, 'size_bytes': 64, 'max_range': 5000.0, 'loss': 0.01},
    'ideal': {'slot': 0.0, 'speed': np.inf, 'bit_rate': np.inf, 'size_bytes': 0, 'max_range': np.inf, 'loss': 0.0},
}


class Link:
    """Broadcast channel with time slots."""

    def __init__(self, cfg, count, seed, wind=None):
        cfg = {'type': 'acoustic', **(cfg or {})}
        kind = cfg.pop('type')
        if kind not in LINKS:
            raise ValueError(f"unknown link '{kind}', use {sorted(LINKS)}")
        check(cfg, LINKS[kind], 'the link of a swarm')
        self.kind, self.s = kind, {**LINKS[kind], **cfg}
        if kind == 'acoustic' and wind is not None:
            self.s['max_range'] = acoustic_range(self.s['max_range'], wind)
        self.airtime = 8.0 * self.s['size_bytes'] / self.s['bit_rate']
        self.slot = max(self.s['slot'], self.airtime)
        self.rng = dice(seed, 50)
        self.next_time, self.sender, self.count = 0.0, 0, count
        self.queue, self.number = [], 0
        self.sent = self.received = 0

    def step(self, t, report, positions, alive):
        """report(i) gives the message of member i. Returns the arrived (receiver, sender, message)."""
        if self.kind == 'ideal':
            messages = [report(i) if alive[i] else None for i in range(self.count)]
            return [(j, i, m) for i, m in enumerate(messages) if m for j in range(self.count) if i != j]
        while t + 1e-9 >= self.next_time:
            i, self.sender = self.sender, (self.sender + 1) % self.count
            if alive[i]:
                message = report(i)
                for j in range(self.count):
                    if i == j or not alive[j]:
                        continue
                    d = float(np.linalg.norm(positions[i] - positions[j]))
                    self.sent += 1
                    lost = 1.0 if d >= self.s['max_range'] else \
                        self.s['loss'] + (1 - self.s['loss']) * (d / self.s['max_range']) ** 4
                    if self.rng.random() >= lost:
                        self.number += 1
                        heapq.heappush(self.queue, (self.next_time + self.airtime + d / self.s['speed'], self.number, j, i, message))
            self.next_time += self.slot
        out = []
        while self.queue and self.queue[0][0] <= t:
            _, _, j, i, message = heapq.heappop(self.queue)
            self.received += 1
            out.append((j, i, message))
        return out
