"""Turns noisy camera detections into one tag per person."""
import math

from .geometry import cell_of


class SurvivorTracker:
    def __init__(self, cfg, same_person=0.7):
        self.needed = cfg.sightings_needed
        self.same_person = same_person
        self.tracks = []        # [sum_x, sum_y, count]

    def add(self, x, y):
        best, best_d = None, self.same_person
        for t in self.tracks:
            d = math.hypot(t[0] / t[2] - x, t[1] / t[2] - y)
            if d < best_d:
                best, best_d = t, d
        if best is None:
            self.tracks.append([x, y, 1])
        else:
            best[0] += x
            best[1] += y
            best[2] += 1

    def tags(self):
        return [(sx / n, sy / n) for sx, sy, n in self.tracks if n >= self.needed]

    def suspects(self):
        """Possible people seen too few times to tag; worth a second look."""
        return [(sx / n, sy / n) for sx, sy, n in self.tracks if n < self.needed]

    def cells(self):
        return {cell_of(x, y) for x, y in self.tags()}
