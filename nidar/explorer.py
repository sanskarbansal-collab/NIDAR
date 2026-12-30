"""Decides where to fly next. Uses only the drone's own map."""
import heapq
import math
from collections import defaultdict
from dataclasses import dataclass

from .geometry import (NEIGHBOURS, cell_of, centre, edge_between, edge_midpoint, line_clear, wrap)

HEADINGS = [k * math.pi / 4 for k in range(8)]
EDGE_VALUE = 10.0      # value of one unknown wall position, in floor points
SUSPECT_VALUE = 6.0    # value of confirming a possible survivor
EDGE_VIEW = 6.0        # m, distance at which the LiDAR should settle an edge


@dataclass
class Goal:
    path: list            # cells to fly through, starting from the current one
    heading: float
    items: frozenset      # what this viewpoint should reveal
    home: bool = False


class Explorer:
    def __init__(self, grid, home, people):
        self.grid = grid
        self.people = people
        self.cfg = grid.cfg
        self.home = home
        self.tries = defaultdict(int)

    # ---- routes -------------------------------------------------------------
    def routes(self, start):
        """Shortest time to every reachable cell, over confirmed openings only."""
        turn_cost = 1.0
        best, parent, reached = {(start, None): 0.0}, {}, {}
        queue = [(0.0, 0, start, None)]
        n = 0
        while queue:
            cost, _, cell, direction = heapq.heappop(queue)
            if cost > best[cell, direction]:
                continue
            if cell not in reached:
                reached[cell] = (cost, direction)
            for d in NEIGHBOURS:
                nxt = (cell[0] + d[0], cell[1] + d[1])
                if not (self.grid.inside(nxt) or nxt == self.home):
                    continue
                if not self.grid.is_open(edge_between(cell, nxt)) or self.grid.blocked(nxt):
                    continue
                c = cost + 1 / self.cfg.speed + (turn_cost if direction not in (None, d) else 0)
                if c < best.get((nxt, d), math.inf):
                    best[nxt, d] = c
                    parent[nxt, d] = (cell, direction)
                    n += 1
                    heapq.heappush(queue, (c, n, nxt, d))
        return reached, parent

    @staticmethod
    def path_to(cell, reached, parent):
        node = (cell, reached[cell][1])
        path = [node[0]]
        while node in parent:
            node = parent[node]
            path.append(node[0])
        return path[::-1]

    def time_home(self, cell):
        reached, _ = self.routes(cell)
        return reached[self.home][0] if self.home in reached else math.inf

    def must_return(self, cell, now):
        left = self.cfg.time_limit - self.cfg.landing_time - self.cfg.return_margin - now
        return self.time_home(cell) * 1.15 >= left

    def go_home(self, cell):
        reached, parent = self.routes(cell)
        if self.home not in reached:
            return None
        return Goal(self.path_to(self.home, reached, parent), math.pi / 2, frozenset(), True)

    # ---- choosing a viewpoint -------------------------------------------------
    def outstanding(self, reached):
        """Everything still worth looking at, as (key, x, y, value, edge or None)."""
        items = {}
        for cell in reached:
            if cell == self.home:
                continue
            for px, py in self.grid.unseen_points(cell):
                key = (cell, px, py)
                if self.tries[key] < 3:
                    items[key] = (cell[0] + px, cell[1] + py, 1.0, None)
            for e in self.grid.unknown_edges(cell):
                if self.tries[e] < 3:
                    items[e] = (*edge_midpoint(e), EDGE_VALUE, e)
        for x, y in self.people.suspects():
            key = ("person", *cell_of(x, y))
            if self.tries[key] < 3:
                items[key] = (x, y, SUSPECT_VALUE, None)
        return items

    def is_visible(self, cell, item):
        x, y = centre(cell)
        px, py, _, edge = item
        d = math.hypot(px - x, py - y)
        if edge is None:
            if not self.cfg.camera_near <= d <= self.cfg.camera_far:
                return False
        else:
            across = abs(px - x) if edge[0] == "v" else abs(py - y)
            if d > EDGE_VIEW or across < 0.35 * d:
                return False
            # Stop just short of the edge itself.
            px, py = x + (px - x) * (1 - 0.05 / d), y + (py - y) * (1 - 0.05 / d)
        return line_clear(x, y, px, py, self.grid.is_open)

    def still_useful(self, goal):
        suspects = {cell_of(x, y) for x, y in self.people.suspects()}
        for key in goal.items:
            if key[0] == "person":
                if key[1:] in suspects:
                    return True
                continue
            if key[0] in ("v", "h"):
                if self.grid.get(key) == "unknown":
                    return True
            elif (key[1], key[2]) in self.grid.unseen_points(key[0]):
                return True
        return False

    def arrived(self, goal):
        """Called after looking from the goal, so impossible items are given up."""
        for key in goal.items:
            self.tries[key] += 1

    def choose(self, pose):
        """The viewpoint that reveals the most for the time it costs."""
        start = cell_of(pose[0], pose[1])
        reached, parent = self.routes(start)
        items = self.outstanding(reached)
        if not items:
            return None
        near = defaultdict(list)
        for key, item in items.items():
            near[cell_of(item[0], item[1])].append((key, item))
        best = None
        for cell, (cost, _) in reached.items():
            if cell == self.home:
                continue
            # Skip cells too far away to beat the best even with a perfect view.
            if best and 60 / (cost + 3) < best[0]:
                continue
            x, y = centre(cell)
            edges, points = [], []
            for dx in range(-6, 7):
                for dy in range(-6, 7):
                    for key, item in near.get((cell[0] + dx, cell[1] + dy), ()):
                        if self.is_visible(cell, item):
                            if item[3] is None:
                                points.append((math.atan2(item[1] - y, item[0] - x), key, item[2]))
                            else:
                                edges.append((key, item[2]))
            if not edges and not points:
                continue
            base = sum(v for _, v in edges)
            for h in HEADINGS:
                seen = [(k, v) for a, k, v in points
                        if abs(wrap(a - h)) <= self.cfg.camera_half_fov - 0.05]
                gain = base + sum(v for _, v in seen)
                if not gain:
                    continue
                turn = abs(wrap(h - pose[2])) / self.cfg.yaw_rate if cost == 0 else 0.7
                score = gain / (cost + turn + 3)
                if best is None or score > best[0]:
                    best = (score, cell, h, frozenset(k for k, _ in seen) | {k for k, _ in edges})
        if best is None:
            return None
        _, cell, h, keys = best
        return Goal(self.path_to(cell, reached, parent), h, keys)
