"""Run from the NIDAR Automation folder:  python3 -m unittest"""
import ast
import math
import unittest
from pathlib import Path

from nidar.config import Config
from nidar.geometry import crossings
from nidar.grid_map import GridMap, OPEN, WALL
from nidar.survivors import SurvivorTracker
from nidar.wall_guard import guard
from sim import maze as mazes
from sim.mission import fly

ROOT = Path(__file__).resolve().parent.parent
REFERENCE = ROOT / "mazes" / "annexure5.txt"


class Parts(unittest.TestCase):
    def test_onboard_code_never_uses_the_simulator(self):
        for f in (ROOT / "nidar").glob("*.py"):
            for node in ast.walk(ast.parse(f.read_text())):
                names = [a.name for a in node.names] if isinstance(node, ast.Import) else \
                    [node.module or ""] if isinstance(node, ast.ImportFrom) else []
                self.assertFalse([n for n in names if n.split(".")[0] == "sim"], f.name)

    def test_reference_maze(self):
        m = mazes.load(REFERENCE)
        self.assertEqual((m.width, m.height, len(m.survivors)), (15, 15, 6))
        self.assertEqual(len(m.reachable()), 225)
        self.assertNotIn(m.entry, m.walls)

    def test_ray_meets_grid_lines_in_order(self):
        hits = [(round(t, 2), e) for t, e, _, _ in crossings(0.5, 0.5, 1, 0, 2.6)]
        self.assertEqual(hits, [(0.5, ("v", 1, 0)), (1.5, ("v", 2, 0)), (2.5, ("v", 3, 0))])

    def test_scan_marks_opening_then_wall(self):
        g = GridMap(Config())
        for _ in range(5):
            g.add_scan((0.5, 0.5, 0.0), [(0.0, 1.48)])
        self.assertEqual(g.get(("v", 1, 0)), OPEN)
        self.assertEqual(g.get(("v", 2, 0)), WALL)

    def test_corner_hit_is_not_evidence_of_a_wall(self):
        g = GridMap(Config())
        a = math.atan2(0.48, 1.45)
        for _ in range(20):
            g.add_scan((0.5, 0.5, 0.0), [(a, math.hypot(0.48, 1.45))])
        self.assertNotEqual(g.get(("h", 1, 1)), WALL)
        self.assertNotEqual(g.get(("v", 2, 0)), WALL)

    def test_guard_stops_motion_into_a_wall(self):
        cfg = Config()
        vx, _ = guard(0.4, 0.0, 0.0, [(0.0, cfg.body_radius + 0.02)], cfg)
        self.assertLess(vx, 0)
        self.assertEqual(guard(0.4, 0.0, 0.0, [(0.0, 3.0)], cfg), (0.4, 0.0))

    def test_single_false_alarm_is_not_tagged(self):
        s = SurvivorTracker(Config())
        s.add(2.5, 2.5)
        self.assertEqual((s.tags(), len(s.suspects())), ([], 1))


class Missions(unittest.TestCase):
    def test_full_exploration_of_reference_maze(self):
        r, _ = fly(mazes.load(REFERENCE), Config(time_limit=1700), 1)
        self.assertEqual((r["cells_right"], r["found"], r["false_tags"]), (225, 6, 0))
        self.assertTrue(r["landed"])
        self.assertEqual(r["contacts"], 0)

    def test_comes_home_before_the_limit(self):
        for limit in (120, 300):
            r, _ = fly(mazes.generate(5), Config(time_limit=limit), 5)
            self.assertTrue(r["landed"])
            self.assertLessEqual(r["time"], limit)


if __name__ == "__main__":
    unittest.main()
