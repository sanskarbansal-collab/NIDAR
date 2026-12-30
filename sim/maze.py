"""The true maze. Only the simulator may use this, never the onboard code."""
import random
from pathlib import Path
from dataclasses import dataclass, field

from nidar.geometry import NEIGHBOURS, cell_edges, edge_between


@dataclass
class Survivor:
    x: float
    y: float
    standing: bool = False     # standing people are visible to the LiDAR

    @property
    def cell(self):
        return (int(self.x), int(self.y))


@dataclass
class Maze:
    width: int
    height: int
    walls: set
    entry: tuple = ("h", 0, 0)
    survivors: list = field(default_factory=list)

    def reachable(self, skip=None):
        seen, todo = {(0, 0)}, [(0, 0)]
        while todo:
            c = todo.pop()
            for d in NEIGHBOURS:
                n = (c[0] + d[0], c[1] + d[1])
                if (n not in seen and n != skip and 0 <= n[0] < self.width
                        and 0 <= n[1] < self.height and edge_between(c, n) not in self.walls):
                    seen.add(n)
                    todo.append(n)
        return seen


def load(path):
    """Read a text maze: '+---+' and '|' are walls, top row first."""
    rows, survivors = [], []
    for line in Path(path).read_text().splitlines():
        if line.startswith("survivor"):
            p = line.split()
            survivors.append(Survivor(float(p[2]), float(p[3]), "standing" in p))
        elif line.strip():
            rows.append(line.rstrip("\n"))
    h, w = len(rows) // 2, len(rows[0]) // 4
    walls = set()
    for r, line in enumerate(rows):
        line = line.ljust(4 * w + 1)
        if r % 2 == 0:
            walls |= {("h", c, h - r // 2) for c in range(w) if line[4 * c + 2] == "-"}
        else:
            walls |= {("v", c, h - 1 - r // 2) for c in range(w + 1) if line[4 * c] == "|"}
    return Maze(w, h, walls, survivors=survivors)


def generate(seed, width=15, height=15, rooms=6, extra_openings=0.25, standing=0.0):
    """Random maze: every cell reachable, some loops, 2x2 rooms, six survivors."""
    rng = random.Random(seed)
    walls = {("v", i, j) for i in range(width + 1) for j in range(height)}
    walls |= {("h", i, j) for i in range(width) for j in range(height + 1)}
    boundary = {e for e in walls if (e[0] == "v" and e[1] in (0, width))
                or (e[0] == "h" and e[2] in (0, height))}
    stack, seen = [(0, 0)], {(0, 0)}
    while stack:
        c = stack[-1]
        options = [n for d in NEIGHBOURS for n in [(c[0] + d[0], c[1] + d[1])]
                   if n not in seen and 0 <= n[0] < width and 0 <= n[1] < height]
        if not options:
            stack.pop()
            continue
        n = rng.choice(options)
        walls.discard(edge_between(c, n))
        seen.add(n)
        stack.append(n)
    room_cells = []
    for _ in range(rooms):
        x, y = rng.randrange(width - 1), rng.randrange(height - 1)
        walls -= {("v", x + 1, y), ("v", x + 1, y + 1), ("h", x, y + 1), ("h", x + 1, y + 1)}
        room_cells.append([(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)])
    for e in sorted(walls - boundary):
        if rng.random() < extra_openings:
            walls.discard(e)
    maze = Maze(width, height, walls)
    walls.discard(maze.entry)
    used = {(0, 0)}
    for i in range(6):
        pool = room_cells[i] if i < len(room_cells) else []
        pool = [c for c in pool if c not in used] or [
            (x, y) for x in range(width) for y in range(height) if (x, y) not in used]
        cell = rng.choice(pool)
        used.add(cell)
        stands = rng.random() < standing
        # A standing person must not seal off part of the maze.
        if stands and len(maze.reachable(skip=cell)) != width * height - 1:
            stands = False
        maze.survivors.append(Survivor(cell[0] + rng.uniform(0.25, 0.75),
                                       cell[1] + rng.uniform(0.25, 0.75), stands))
    return maze
