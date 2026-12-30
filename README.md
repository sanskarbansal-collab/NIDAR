# NIDAR Automation

Software for the NIDAR AirMouse drone. So far it contains only the 2D simulator
and the logic it tests. **Nothing here connects to or flies a real drone.**

## Run it

Needs Python 3.9 or newer and no extra packages. From this folder:

```sh
python3 simulate.py                 # rulebook reference maze
python3 simulate.py --seed 7        # one random maze
python3 simulate.py --batch 100     # 100 random mazes, summary only
python3 simulate.py --minutes 14.5 --speed 0.5
python3 -m unittest                 # tests
```

Single runs write `output/replay.html`. Open it in a browser to watch the flight.

## Layout

| Path | Purpose |
|---|---|
| `nidar/` | Onboard logic: map, explorer, survivor tagging, wall guard, settings |
| `sim/` | True maze, simulated drone and sensors, scoring, replay |
| `mazes/annexure5.txt` | Rulebook reference maze, extracted from the drawing |
| `tests/` | Automatic checks |

`nidar/` must never import `sim/`: the onboard code cannot be allowed to see the
true maze. A test enforces this.

## Assumptions to replace with measurements

- Position error about 3 cm and heading error about 0.5 degrees, drifting slowly.
  LiDAR localisation itself is **not** simulated.
- A survivor in clear view, 1.25 to 4 m away, is detected in 60% of camera frames.
- Walls are 1.5 inches thick, on an exact 1 m grid, and the arena size is known.
- The drone fits in a 56 cm circle and can fly over sitting or lying people.
- No propeller airflow, vibration, tilt or battery model; only a time limit.






Jetson with carrier board, heatsink and fan ,200grams
D455 with the USB cable you'll use, 160g with cable 
RPLIDAR C1 with cable/adapter 110g
Cube Orange+ with its carrier board, 130g apprx
Optical flow sensor, 20-30g
One 4S battery, 300gms
One motor with screws, 80gms
One ESC with wires, 30gms
One propeller, 8gms
RC receiver, telemetry/Wi-Fi, power module, voltage converters, i only have receiver, which is around 30gms
Current F450, ready to fly with battery, what do you mean by that? total weight or what?


Measurements
