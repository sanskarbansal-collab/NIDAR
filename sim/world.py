"""Simulated drone and sensors: motion, position error, LiDAR, survivor camera."""
import math
import random
from dataclasses import dataclass

from nidar.geometry import cell_of, crossings, line_clear, wrap


@dataclass
class Noise:
    """Assumed sensor quality. Replace with measured values after bench tests."""
    position: float = 0.03               # m, slowly drifting error of the estimate
    yaw: float = math.radians(0.5)
    gust: float = 0.04                   # m/s, unwanted drift the controller fights
    lidar: float = 0.02                  # m
    lidar_dropout: float = 0.02
    detect_chance: float = 0.6           # per camera frame, survivor in clear view
    detect_bearing: float = math.radians(1)
    detect_range: float = 0.03           # fraction of the distance
    false_alarm: float = 0.002           # per camera frame


class World:
    WALL_HALF = 0.019                    # m, half of a 1.5 inch wall
    PERSON = 0.2                         # m, radius of a standing person

    def __init__(self, maze, cfg, noise, seed):
        self.maze, self.cfg, self.noise = maze, cfg, noise
        self.rng = random.Random(seed)
        self.x, self.y = cfg.pad
        self.yaw = math.pi / 2
        self.vx = self.vy = 0.0
        g = self.rng.gauss
        self.err = [g(0, noise.position), g(0, noise.position), g(0, noise.yaw)]
        self.gust = [0.0, 0.0]
        self.travelled = 0.0

    def estimate(self):
        return (self.x + self.err[0], self.y + self.err[1], wrap(self.yaw + self.err[2]))

    def step(self, vx, vy, yaw_rate, dt):
        n, g = self.noise, self.rng.gauss
        dvx, dvy = vx - self.vx, vy - self.vy
        dv, limit = math.hypot(dvx, dvy), self.cfg.accel * dt
        k = min(1.0, limit / dv) if dv else 0.0
        self.vx += dvx * k
        self.vy += dvy * k
        keep = math.exp(-dt / 2.0)
        mix = math.sqrt(1 - keep * keep)
        self.gust = [v * keep + mix * g(0, n.gust) for v in self.gust]
        mx, my = (self.vx + self.gust[0]) * dt, (self.vy + self.gust[1]) * dt
        self.x += mx
        self.y += my
        self.travelled += math.hypot(mx, my)
        self.yaw = wrap(self.yaw + yaw_rate * dt)
        keep = math.exp(-dt / 5.0)
        mix = math.sqrt(1 - keep * keep)
        for i, s in enumerate((n.position, n.position, n.yaw)):
            self.err[i] = self.err[i] * keep + mix * g(0, s)

    def is_free(self, edge):
        return edge not in self.maze.walls

    def lidar(self, rays=180, max_range=12.0):
        """Fewer rays than the C1 really gives (about 500), to stay cautious."""
        scan, g = [], self.rng.gauss
        standing = [s for s in self.maze.survivors if s.standing]
        for k in range(rays):
            b = 2 * math.pi * k / rays
            if self.rng.random() < self.noise.lidar_dropout:
                scan.append((b, None))
                continue
            dx, dy = math.cos(self.yaw + b), math.sin(self.yaw + b)
            hit = None
            for t, edge, _, cos in crossings(self.x, self.y, dx, dy, max_range):
                if edge in self.maze.walls:
                    hit = t - self.WALL_HALF / max(cos, 0.05)
                    break
            for s in standing:
                rx, ry = s.x - self.x, s.y - self.y
                ahead = rx * dx + ry * dy
                side2 = rx * rx + ry * ry - ahead * ahead
                if ahead > 0 and side2 < self.PERSON ** 2:
                    t = ahead - math.sqrt(self.PERSON ** 2 - side2)
                    hit = t if hit is None else min(hit, t)
            scan.append((b, None if hit is None else max(0.05, hit + g(0, self.noise.lidar))))
        return scan

    def camera(self):
        """Detected survivors as estimated map positions."""
        n, g, cfg = self.noise, self.rng.gauss, self.cfg
        ex, ey, eyaw = self.estimate()
        found = []
        for s in self.maze.survivors:
            d = math.hypot(s.x - self.x, s.y - self.y)
            if not cfg.camera_near <= d <= cfg.camera_far:
                continue
            b = wrap(math.atan2(s.y - self.y, s.x - self.x) - self.yaw)
            if abs(b) > cfg.camera_half_fov or not line_clear(self.x, self.y, s.x, s.y, self.is_free):
                continue
            if self.rng.random() < n.detect_chance:
                r, a = d * (1 + g(0, n.detect_range)), eyaw + b + g(0, n.detect_bearing)
                found.append((ex + r * math.cos(a), ey + r * math.sin(a)))
        if self.rng.random() < n.false_alarm:
            r, a = self.rng.uniform(1.3, 4), eyaw + self.rng.uniform(-0.7, 0.7)
            found.append((ex + r * math.cos(a), ey + r * math.sin(a)))
        return found

    def clearance(self):
        """Gap between the prop guards and the nearest wall or standing person."""
        cx, cy = cell_of(self.x, self.y)
        best = math.inf
        for i in range(cx - 1, cx + 3):
            for j in range(cy - 1, cy + 3):
                if ("v", i, j) in self.maze.walls:
                    dy = max(j - self.y, 0, self.y - j - 1)
                    best = min(best, math.hypot(i - self.x, dy) - self.WALL_HALF)
                if ("h", i, j) in self.maze.walls:
                    dx = max(i - self.x, 0, self.x - i - 1)
                    best = min(best, math.hypot(j - self.y, dx) - self.WALL_HALF)
        for s in self.maze.survivors:
            if s.standing:
                best = min(best, math.hypot(s.x - self.x, s.y - self.y) - self.PERSON)
        return best - self.cfg.body_radius
