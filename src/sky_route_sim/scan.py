"""What an ideal distance sensor would hit around a point. The sensor model adds its faults on top."""
from math import cos, pi, sin

from .geometry import bounds, ray

BEAMS = 72
DIRECTIONS = [(cos(2 * pi * k / BEAMS), sin(2 * pi * k / BEAMS)) for k in range(BEAMS)]


def cast(district, obstacles, x, y, z, reach):
    """(dx, dy) of the first thing in each direction within reach."""
    near = [b["polygon"] for b in district.buildings_near(x, y, reach) if b["height"] >= z]
    for o in obstacles:
        x0, y0, x1, y1 = bounds(o["polygon"])
        if o["low"] <= z <= o["high"] and x0 - reach <= x <= x1 + reach and y0 - reach <= y <= y1 + reach:
            near.append(o["polygon"])
    if not near:
        return ()
    hits = []
    for dx, dy in DIRECTIONS:
        d = min(ray(p, x, y, dx, dy) for p in near)
        if d <= reach:
            hits.append((dx * d, dy * d))
    return tuple(hits)
