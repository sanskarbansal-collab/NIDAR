"""Flies one complete simulated mission and scores it against the true maze."""
import math

from nidar.explorer import Explorer
from nidar.geometry import cell_edges, cell_of, centre, wrap
from nidar.grid_map import GridMap, OPEN, WALL
from nidar.survivors import SurvivorTracker
from nidar.wall_guard import guard
from .world import Noise, World

DT = 0.1
SENSE_EVERY = 5         # 2 Hz; the real LiDAR gives 10 scans a second


def fly(maze, cfg, seed=0, noise=None, record=False):
    cfg.width, cfg.height, cfg.entry = maze.width, maze.height, maze.entry
    world = World(maze, cfg, noise or Noise(), seed)
    grid, people = GridMap(cfg), SurvivorTracker(cfg)
    home = cell_of(*cfg.pad)
    brain = Explorer(grid, home, people)

    t, tick = cfg.takeoff_time, 0
    goal, waypoints, hold = None, [], 0.0
    entered = returning = landed = touching = False
    reason, contacts, tightest = "", 0, math.inf
    log = {"track": [], "edges": [], "tags": []}
    hard_stop = cfg.time_limit + 120
    last_cell = None

    def follow(g):
        # Drop middle points of straight runs, so the drone only slows at corners.
        pts = g.path
        keep = [p for k, p in enumerate(pts) if 0 < k and (
            k == len(pts) - 1 or (pts[k + 1][0] - p[0], pts[k + 1][1] - p[1])
            != (p[0] - pts[k - 1][0], p[1] - pts[k - 1][1]))]
        return [cfg.pad if p == home else centre(p) for p in keep] or [centre(pts[-1])]

    def head_home():
        g = brain.go_home(cell)
        return (g, follow(g)) if g else (None, [])

    while t < hard_stop:
        pose = world.estimate()
        cell = cell_of(pose[0], pose[1])
        if tick % SENSE_EVERY == 0:
            changed = grid.add_scan(pose, world.lidar())
            grid.add_camera_view(pose)
            for p in world.camera():
                if grid.inside(cell_of(*p)):
                    people.add(*p)
            if record:
                log["track"].append([round(t, 1), round(world.x, 2), round(world.y, 2),
                                     round(world.yaw, 2)])
                log["edges"] += [[round(t, 1), *e, s] for e, s in changed]
                tags = [[round(a, 2), round(b, 2)] for a, b in people.tags()]
                if not log["tags"] or log["tags"][-1][1] != tags:
                    log["tags"].append([round(t, 1), tags])

        # --- decisions ---
        if not entered:
            if not waypoints:
                waypoints = [(0.5, 0.5)]
            elif math.hypot(pose[0] - 0.5, pose[1] - 0.5) < 0.1:
                entered, waypoints = True, []
        elif not returning:
            if cell != last_cell and brain.must_return(cell, t):
                returning, reason = True, "time limit"
                goal, waypoints = head_home()
            elif goal and any(grid.blocked(c) for c in goal.path if c != cell):
                goal, waypoints = None, []
            elif goal and tick % SENSE_EVERY == 0 and not brain.still_useful(goal):
                # Seen on the way. Finish at a cell centre before turning off.
                if math.dist(pose[:2], centre(cell)) < 0.12:
                    goal, waypoints = None, []
            if goal is None and not returning:
                goal = brain.choose(pose)
                hold = 0.0
                if goal is None:
                    returning, reason = True, "finished"
                    goal, waypoints = head_home()
                else:
                    waypoints = follow(goal)
        last_cell = cell

        # --- fly ---
        vx = vy = 0.0
        want_yaw = math.pi / 2 if not goal else goal.heading
        if waypoints:
            tx, ty = waypoints[0]
            dx, dy = tx - pose[0], ty - pose[1]
            d = math.hypot(dx, dy)
            last = len(waypoints) == 1
            if d < (0.06 if last else 0.1):
                if not (last and not entered):
                    waypoints.pop(0)
                if last and returning:
                    landed = True
                    break
            else:
                v = min(cfg.speed, math.sqrt(2 * 0.7 * cfg.accel * d), 1.5 * d + 0.05)
                vx, vy = v * dx / d, v * dy / d
            if d > 0.7:
                want_yaw = math.atan2(dy, dx)
        elif goal and not returning:
            # Hold position at the viewpoint and look.
            gx, gy = centre(goal.path[-1])
            vx, vy = 0.8 * (gx - pose[0]), 0.8 * (gy - pose[1])
            if abs(wrap(want_yaw - pose[2])) < 0.06:
                hold += DT
                if hold > 2.2 or not brain.still_useful(goal):
                    brain.arrived(goal)
                    goal = None
        turn = max(-cfg.yaw_rate, min(cfg.yaw_rate, 2.5 * wrap(want_yaw - pose[2])))
        if tick % 2 == 0:
            near = world.lidar(rays=72, max_range=1.2)
        vx, vy = guard(vx, vy, world.yaw, near, cfg)
        world.step(vx, vy, turn, DT)

        gap = world.clearance()
        tightest = min(tightest, gap)
        if gap < 0 and not touching:
            contacts += 1
        touching = gap < 0
        t += DT
        tick += 1

    if landed:
        t += cfg.landing_time
    result = score(maze, grid, people)
    result.update(time=round(t, 1), landed=landed, reason=reason or "stuck",
                  distance=round(world.travelled, 1), contacts=contacts,
                  tightest_gap=round(tightest, 3),
                  landing_error=round(math.dist((world.x, world.y), cfg.pad), 3) if landed else None)
    return result, log


def score(maze, grid, people):
    reachable = maze.reachable()
    truth = {True: WALL, False: OPEN}
    good = sum(all(grid.get(e) == truth[e in maze.walls] for e in cell_edges(c))
               for c in reachable)
    wrong = {e for c in reachable for e in cell_edges(c)
             if grid.get(e) not in ("unknown", truth[e in maze.walls])}
    actual = {s.cell for s in maze.survivors}
    tagged = people.cells()
    return dict(cells=len(reachable), cells_right=good, wrong_edges=len(wrong),
                survivors=len(actual), found=len(actual & tagged),
                false_tags=len(tagged - actual))
