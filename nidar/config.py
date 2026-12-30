"""Settings used by the onboard logic. Change numbers here, not in the code."""
from dataclasses import dataclass
import math


@dataclass
class Config:
    # Arena (assumed known before the flight)
    width: int = 15
    height: int = 15
    entry: tuple = ("h", 0, 0)
    pad: tuple = (0.5, -0.5)

    # Flight
    speed: float = 0.4             # m/s
    accel: float = 0.6             # m/s^2
    yaw_rate: float = math.radians(60)
    body_radius: float = 0.28      # circle around all four prop guards, any heading
    wall_gap: float = 0.09         # m, free space the wall guard defends beyond the guards
    time_limit: float = 570.0      # s, latest landing time
    return_margin: float = 25.0    # s, spare time kept on the way home
    takeoff_time: float = 8.0
    landing_time: float = 12.0

    # Map
    map_range: float = 8.0         # ignore LiDAR hits beyond this
    votes_needed: int = 4

    # Survivor camera: D455 at 1.2 m height, tilted about 15 deg down.
    # Closer than camera_near the floor is below the picture.
    camera_half_fov: float = math.radians(40)
    camera_near: float = 1.25
    camera_far: float = 4.0
    looks_needed: int = 3          # camera frames per floor point
    sightings_needed: int = 3      # detections before a survivor is tagged
