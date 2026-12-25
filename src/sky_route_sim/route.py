"""Routes around everything the map knows about: a grid, the shortest way to a target, then straightened."""
import heapq
from math import ceil, hypot, inf

from .geometry import bounds, distance

CELL = 5.0
STEP = 1.25                              # distance between two checks along a straight line
EXTRA = CELL * 0.7072 + STEP / 2         # makes a free cell mean: every point in it keeps the clearance
MOVES = [(dx, dy, hypot(dx, dy)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]


class RouteGrid:
    def __init__(self, district, lim, altitude=None, clearance=None):
        self.half = lim.fence_m - lim.clearance_m
        self.n = int(2 * self.half / CELL)
        self.free = bytearray(b"\x01") * (self.n * self.n)
        keep = (lim.route_clearance_m if clearance is None else clearance) + EXTRA
        for poly in district.walls(lim.altitude_m if altitude is None else altitude):
            x0, y0, x1, y1 = bounds(poly)
            (i0, j0), (i1, j1) = self.cell(x0 - keep, y0 - keep), self.cell(x1 + keep, y1 + keep)
            for i in range(max(0, i0), min(self.n, i1 + 1)):
                for j in range(max(0, j0), min(self.n, j1 + 1)):
                    if self.free[i * self.n + j] and distance(poly, *self.centre(i, j)) < keep:
                        self.free[i * self.n + j] = 0

    def cell(self, x, y):
        return int((x + self.half) // CELL), int((y + self.half) // CELL)

    def centre(self, i, j):
        return (i + 0.5) * CELL - self.half, (j + 0.5) * CELL - self.half

    def is_free(self, i, j):
        return 0 <= i < self.n and 0 <= j < self.n and bool(self.free[i * self.n + j])

    def nearest_free(self, x, y, reach=3):
        i, j = self.cell(x, y)
        options = [(hypot(a, b), i + a, j + b) for a in range(-reach, reach + 1) for b in range(-reach, reach + 1) if self.is_free(i + a, j + b)]
        return min(options)[1:] if options else None

    def sees(self, a, b):
        n = max(1, ceil(hypot(b[0] - a[0], b[1] - a[1]) / STEP))
        return all(self.is_free(*self.cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)) for k in range(n + 1))

    def field(self, targets):
        return Field(self, targets)

    def path(self, start, goal):
        return self.field([goal]).path_from(*start)


class Field:
    """The shortest way to the nearest target, known in advance from everywhere. Looking it up in flight is cheap."""

    def __init__(self, grid, targets):
        self.grid, n = grid, grid.n
        self.cost, self.next, self.target = [inf] * (n * n), [-1] * (n * n), [None] * (n * n)
        queue = []
        for t in targets:
            c = grid.nearest_free(*t, reach=0)
            if c:
                k = c[0] * n + c[1]
                self.cost[k], self.target[k] = 0.0, tuple(t)
                heapq.heappush(queue, (0.0, k))
        while queue:
            cost, k = heapq.heappop(queue)
            if cost > self.cost[k]:
                continue
            i, j = divmod(k, n)
            for di, dj, d in MOVES:
                if grid.is_free(i + di, j + dj):
                    m = (i + di) * n + j + dj
                    if cost + d < self.cost[m] - 1e-9:
                        self.cost[m], self.next[m], self.target[m] = cost + d, k, self.target[k]
                        heapq.heappush(queue, (cost + d, m))

    def path_from(self, x, y):
        """Corner points from here to the nearest target, or None when there is no way."""
        g = self.grid
        c = g.nearest_free(x, y)
        if c is None or self.cost[c[0] * g.n + c[1]] == inf:
            return None
        k, points = c[0] * g.n + c[1], [(x, y)]
        target = self.target[k]
        while self.next[k] >= 0:
            points.append(g.centre(*divmod(k, g.n)))
            k = self.next[k]
        points.append(target)
        path, i = [points[0]], 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not g.sees(points[i], points[j]):
                j -= 1
            path.append(points[j])
            i = j
        return self._cut_corners(path)

    def _cut_corners(self, path):
        """Moves each corner back towards the previous point for as long as the next one stays in sight."""
        for _ in range(4):               # an even number, so the path ends the right way round
            for i in range(1, len(path) - 1):
                a, b, c = path[i - 1], path[i], path[i + 1]
                good, bad = 1.0, 0.0
                for _ in range(7):
                    t = (good + bad) / 2
                    if self.grid.sees((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), c):
                        good = t
                    else:
                        bad = t
                path[i] = (a[0] + (b[0] - a[0]) * good, a[1] + (b[1] - a[1]) * good)
            path.reverse()
            for i in range(len(path) - 2, 0, -1):
                if hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]) < CELL:
                    if self.grid.sees(path[i - 1], path[i + 1]):
                        del path[i]
        return path
