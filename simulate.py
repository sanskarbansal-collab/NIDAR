#!/usr/bin/env python3
"""Run the maze simulator.

  python3 simulate.py                     the rulebook's reference maze + replay page
  python3 simulate.py --seed 7            one random maze + replay page
  python3 simulate.py --batch 100         many random mazes, summary only
  python3 simulate.py --minutes 9 --speed 0.4
"""
import argparse
import os
import statistics
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from nidar.config import Config
from sim import maze as mazes
from sim.mission import fly
from sim.replay import write_replay

HERE = Path(__file__).resolve().parent


def make_config(a):
    return Config(speed=a.speed, time_limit=a.minutes * 60)


def one(job):
    seed, a = job
    maze = mazes.generate(seed, a.size, a.size, standing=a.standing)
    return seed, fly(maze, make_config(a), seed)[0]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--maze", default=str(HERE / "mazes" / "annexure5.txt"))
    p.add_argument("--seed", type=int, help="use a random maze with this number")
    p.add_argument("--batch", type=int, help="number of random mazes to run")
    p.add_argument("--minutes", type=float, default=9.5, help="latest landing time")
    p.add_argument("--speed", type=float, default=0.4, help="m/s")
    p.add_argument("--size", type=int, default=15, help="random maze size in metres")
    p.add_argument("--standing", type=float, default=0.0,
                   help="chance that a survivor is standing (0 to 1)")
    p.add_argument("--out", default=str(HERE / "output" / "replay.html"))
    a = p.parse_args()

    if a.batch:
        with ProcessPoolExecutor(max(1, os.cpu_count() // 2 - 1)) as pool:
            rows = list(pool.map(one, [(s, a) for s in range(a.batch)]))
        summary(rows, a)
        return
    if a.seed is None:
        maze, name = mazes.load(a.maze), Path(a.maze).stem
    else:
        maze, name = mazes.generate(a.seed, a.size, a.size, standing=a.standing), f"random {a.seed}"
    result, log = fly(maze, make_config(a), a.seed or 0, record=True)
    for k, v in result.items():
        print(f"{k:14} {v}")
    write_replay(a.out, maze, log, result, name)
    print(f"\nReplay: {a.out}")


def summary(rows, a):
    r = [x for _, x in rows]
    n = len(r)
    mean = lambda k: statistics.mean(x[k] for x in r)
    mapped = [100 * x["cells_right"] / x["cells"] for x in r]
    print(f"{n} random {a.size}x{a.size} mazes, {a.speed} m/s, land within {a.minutes} min")
    print(f"  landed back on pad   {sum(x['landed'] for x in r)}/{n}")
    print(f"  landed after limit   {sum(x['time'] > a.minutes * 60 for x in r)}/{n}")
    print(f"  explored everything  {sum(x['reason'] == 'finished' for x in r)}/{n}")
    print(f"  cells mapped right   mean {statistics.mean(mapped):.1f}%  worst {min(mapped):.1f}%")
    print(f"  wrong wall/openings  {sum(x['wrong_edges'] for x in r)} in total")
    print(f"  survivors found      {sum(x['found'] for x in r)}/{sum(x['survivors'] for x in r)}"
          f"  (all found in {sum(x['found'] == x['survivors'] for x in r)}/{n} mazes)")
    print(f"  wrong survivor tags  {sum(x['false_tags'] for x in r)}")
    print(f"  wall contacts        {sum(x['contacts'] for x in r)}, tightest gap "
          f"{100 * min(x['tightest_gap'] for x in r):.0f} cm")
    print(f"  flight time          mean {mean('time') / 60:.1f} min, longest {max(x['time'] for x in r) / 60:.1f}")
    print(f"  distance             mean {mean('distance'):.0f} m")
    bad = [s for s, x in rows if not x["landed"] or x["contacts"] or x["wrong_edges"] or x["false_tags"]]
    if bad:
        print(f"  look at seeds        {bad[:15]}")


if __name__ == "__main__":
    main()
