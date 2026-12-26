"""WGS84 latitude and longitude to local metres (x east, y north) around one anchor, and back."""
from math import cos, hypot, radians, sin, sqrt

A = 6378137.0                 # WGS84 ellipsoid
E2 = 6.69437999014e-3


def _ecef(lat, lon):
    p, q = radians(lat), radians(lon)
    n = A / sqrt(1 - E2 * sin(p) ** 2)
    return n * cos(p) * cos(q), n * cos(p) * sin(q), n * (1 - E2) * sin(p)


class LocalFrame:
    def __init__(self, lat, lon):
        self.lat, self.lon = lat, lon
        self._origin = _ecef(lat, lon)
        p, q = radians(lat), radians(lon)
        self._east = (-sin(q), cos(q), 0.0)
        self._north = (-sin(p) * cos(q), -sin(p) * sin(q), cos(p))
        n = A / sqrt(1 - E2 * sin(p) ** 2)
        self._per_lat = radians(1) * n * (1 - E2) / (1 - E2 * sin(p) ** 2)
        self._per_lon = radians(1) * n * cos(p)

    def to_local(self, lat, lon):
        d = [a - b for a, b in zip(_ecef(lat, lon), self._origin)]
        return sum(a * b for a, b in zip(d, self._east)), sum(a * b for a, b in zip(d, self._north))

    def to_geodetic(self, x, y):
        lat, lon = self.lat, self.lon
        for _ in range(20):
            e, n = self.to_local(lat, lon)
            lat += (y - n) / self._per_lat
            lon += (x - e) / self._per_lon
            if hypot(x - e, y - n) < 1e-6:
                break
        return lat, lon
