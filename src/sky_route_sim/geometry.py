"""Small flat-geometry helpers. Polygons are lists of (x, y) without a repeated last point."""
from math import hypot, inf


def inside(poly, x, y):
    hit = False
    x0, y0 = poly[-1]
    for x1, y1 in poly:
        if (y1 > y) != (y0 > y) and x < (x0 - x1) * (y - y1) / (y0 - y1) + x1:
            hit = not hit
        x0, y0 = x1, y1
    return hit


def to_segment(x, y, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / length2))
    return hypot(x - x0 - t * dx, y - y0 - t * dy)


def distance(poly, x, y):
    """Metres to the polygon, 0 inside it."""
    if inside(poly, x, y):
        return 0.0
    return min(to_segment(x, y, *poly[i - 1], *poly[i]) for i in range(len(poly)))


def ray(poly, x, y, dx, dy):
    """Metres along the direction (dx, dy) until the outline, or infinity."""
    best = inf
    x0, y0 = poly[-1]
    for x1, y1 in poly:
        ex, ey = x1 - x0, y1 - y0
        cross = dx * ey - dy * ex
        if cross:
            t = ((x0 - x) * ey - (y0 - y) * ex) / cross
            u = ((x0 - x) * dy - (y0 - y) * dx) / cross
            if 0 <= u <= 1 and 0 <= t < best:
                best = t
        x0, y0 = x1, y1
    return best


def bounds(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)
