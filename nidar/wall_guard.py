"""Last check on every velocity command, using the live LiDAR and not the map."""
import math


def guard(vx, vy, yaw, scan, cfg):
    """Limit speed towards anything near, and back away if it is too near.

    scan: list of (bearing from the nose, range or None).
    """
    keep = cfg.body_radius + cfg.wall_gap
    for _ in range(2):              # twice, so opposite walls settle
        for bearing, rng in scan:
            if rng is None or rng > keep + 0.5:
                continue
            ux, uy = math.cos(yaw + bearing), math.sin(yaw + bearing)
            allowed = 1.5 * (rng - keep)
            towards = vx * ux + vy * uy
            if towards > allowed:
                vx -= (towards - allowed) * ux
                vy -= (towards - allowed) * uy
    speed = math.hypot(vx, vy)
    if speed > cfg.speed:
        vx, vy = vx * cfg.speed / speed, vy * cfg.speed / speed
    return vx, vy
