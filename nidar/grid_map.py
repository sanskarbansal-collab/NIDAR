"""The drone's own map, built only from LiDAR scans and its estimated position."""
import math
from collections import defaultdict

from .geometry import cell_edges, crossings, line_clear

UNKNOWN, OPEN, WALL = "unknown", "open", "wall"
FLOOR_POINTS = ((0.5, 0.5), (0.2, 0.2), (0.8, 0.2), (0.2, 0.8), (0.8, 0.8))


class GridMap:
    def __init__(self, cfg):
        self.cfg = cfg
        self.votes = defaultdict(int)
        self.state = {}
        self.off_grid = defaultdict(int)
        self.looks = defaultdict(int)
        # The arena boundary is the geofence, so it is never treated as passable.
        w, h = cfg.width, cfg.height
        for i in range(w):
            self.state["h", i, 0] = self.state["h", i, h] = WALL
        for j in range(h):
            self.state["v", 0, j] = self.state["v", w, j] = WALL
        self.state[cfg.entry] = OPEN
        self.fixed = frozenset(self.state)

    def inside(self, cell):
        return 0 <= cell[0] < self.cfg.width and 0 <= cell[1] < self.cfg.height

    def get(self, edge):
        return self.state.get(edge, UNKNOWN)

    def is_open(self, edge):
        return self.state.get(edge) == OPEN

    def add_scan(self, pose, scan):
        """scan: list of (bearing from the nose, range). range None = no return."""
        x, y, yaw = pose
        changed = []
        for bearing, rng in scan:
            if rng is None:
                continue
            a = yaw + bearing
            hx, hy = x + rng * math.cos(a), y + rng * math.sin(a)
            # Near a grid corner the hit could belong to either of two walls.
            corner = abs(hx - round(hx)) < 0.15 and abs(hy - round(hy)) < 0.15
            on_grid = False
            for t, edge, along, cos in crossings(
                    x, y, math.cos(a), math.sin(a), min(rng + 0.6, self.cfg.map_range)):
                beyond = (rng - t) * cos
                usable = 0.15 < along < 0.85 and cos > 0.3
                if beyond > 0.2:
                    if usable:
                        self._vote(edge, -1, changed)
                elif beyond >= -0.12:
                    on_grid = True
                    if usable and not corner:
                        self._vote(edge, +1, changed)
                    break
                else:
                    break
            if not on_grid and rng < 4.0:
                self._off_grid_hit(hx, hy)
        return changed

    def _vote(self, edge, value, changed):
        if edge in self.fixed:
            return
        kind, i, j = edge
        if not (0 <= i < self.cfg.width and 0 <= j < self.cfg.height):
            return
        # Capped so that a wrong early belief can still be corrected later.
        v = self.votes[edge] = max(-20, min(20, self.votes[edge] + value))
        n = self.cfg.votes_needed
        new = WALL if v >= n else OPEN if v <= -n else self.get(edge)
        if new != self.get(edge):
            self.state[edge] = new
            changed.append((edge, new))

    def _off_grid_hit(self, px, py):
        fx, fy = px % 1, py % 1
        if 0.2 < fx < 0.8 and 0.2 < fy < 0.8:
            self.off_grid[math.floor(px), math.floor(py)] += 1

    def blocked(self, cell):
        """Something the LiDAR can see (a standing person) is inside the cell."""
        return self.off_grid.get(cell, 0) >= 12

    def add_camera_view(self, pose):
        """Record which floor points the camera has just looked at."""
        x, y, yaw = pose
        cfg = self.cfg
        reach = math.ceil(cfg.camera_far)
        cx0, cy0 = math.floor(x), math.floor(y)
        for cx in range(max(0, cx0 - reach), min(cfg.width, cx0 + reach + 1)):
            for cy in range(max(0, cy0 - reach), min(cfg.height, cy0 + reach + 1)):
                for k, (px, py) in enumerate(FLOOR_POINTS):
                    key = (cx, cy, k)
                    if self.looks.get(key, 0) >= cfg.looks_needed:
                        continue
                    dx, dy = cx + px - x, cy + py - y
                    d = math.hypot(dx, dy)
                    if not cfg.camera_near <= d <= cfg.camera_far:
                        continue
                    off = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
                    if abs(off) <= cfg.camera_half_fov and line_clear(
                            x, y, cx + px, cy + py, self.is_open):
                        self.looks[key] += 1

    def unseen_points(self, cell):
        """Floor points still to look at. One hidden corner per cell is accepted."""
        n = self.cfg.looks_needed
        left = [p for k, p in enumerate(FLOOR_POINTS)
                if self.looks.get((cell[0], cell[1], k), 0) < n]
        return left if len(left) > 1 else []

    def unknown_edges(self, cell):
        return [e for e in cell_edges(cell) if self.get(e) == UNKNOWN]
