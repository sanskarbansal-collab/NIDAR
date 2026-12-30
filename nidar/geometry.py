"""Grid geometry shared by the onboard code and the simulator.

Axes: x right, y up, metres. The arena's bottom-left corner is (0, 0) and
cells are 1 m, so cell (cx, cy) covers cx..cx+1, cy..cy+1.

Edges are the possible wall positions between cells:
    ("v", i, j)  the line x = i, between cells (i-1, j) and (i, j)
    ("h", i, j)  the line y = j, between cells (i, j-1) and (i, j)
"""
import math

NEIGHBOURS = ((1, 0), (0, 1), (-1, 0), (0, -1))


def edge_between(a, b):
    (ax, ay), (bx, by) = a, b
    if ay == by:
        return ("v", max(ax, bx), ay)
    return ("h", ax, max(ay, by))


def cell_edges(cell):
    x, y = cell
    return (("v", x + 1, y), ("h", x, y + 1), ("v", x, y), ("h", x, y))


def edge_cells(edge):
    kind, i, j = edge
    return ((i - 1, j), (i, j)) if kind == "v" else ((i, j - 1), (i, j))


def edge_midpoint(edge):
    kind, i, j = edge
    return (i, j + 0.5) if kind == "v" else (i + 0.5, j)


def cell_of(x, y):
    return (math.floor(x), math.floor(y))


def centre(cell):
    return (cell[0] + 0.5, cell[1] + 0.5)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def crossings(x, y, dx, dy, max_range):
    """Grid lines met by a ray, nearest first.

    Yields (distance, edge, along, cos): along is 0..1 along the edge, and cos
    is how square-on the ray meets it. (dx, dy) must be a unit vector.
    """
    cx, cy = math.floor(x), math.floor(y)
    adx, ady = abs(dx), abs(dy)
    if adx > 1e-9:
        tx = ((cx + 1 - x) if dx > 0 else (x - cx)) / adx
        step_x = 1 / adx
    else:
        tx, step_x = math.inf, math.inf
    if ady > 1e-9:
        ty = ((cy + 1 - y) if dy > 0 else (y - cy)) / ady
        step_y = 1 / ady
    else:
        ty, step_y = math.inf, math.inf
    while True:
        if tx < ty:
            if tx > max_range:
                return
            line = cx + 1 if dx > 0 else cx
            yield tx, ("v", line, cy), y + tx * dy - cy, adx
            cx += 1 if dx > 0 else -1
            tx += step_x
        else:
            if ty > max_range:
                return
            line = cy + 1 if dy > 0 else cy
            yield ty, ("h", cx, line), x + ty * dx - cx, ady
            cy += 1 if dy > 0 else -1
            ty += step_y


def line_clear(x, y, px, py, passable):
    """True if every edge crossed between the two points satisfies passable."""
    d = math.hypot(px - x, py - y)
    if d < 1e-6:
        return True
    for _, edge, _, _ in crossings(x, y, (px - x) / d, (py - y) / d, d - 1e-6):
        if not passable(edge):
            return False
    return True
