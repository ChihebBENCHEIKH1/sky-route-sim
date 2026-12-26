"""What the drone can measure. Everything the safety layer and the controller know comes from here."""
from math import cos, exp, hypot, pi, sin, sqrt

from .intent import Pose, Scan
from .quat import from_rotation, multiply, unit, yaw_of
from .scan import cast

DRIFT_M, DRIFT_S = 0.35, 30.0        # slow position error and how fast it wanders, assumed
LEAN = 0.05                          # m/s2: speed by feel alone goes wrong this fast, as with a 0.3 degree level error, assumed
NOISE = {"position": 0.04, "speed": 0.05, "angle": 0.003, "rate": 0.01, "rpm": 0.004, "range": 0.05, "height": 0.04}


class Sensors:
    def __init__(self, rng):
        self.rng = rng
        self.drift = [rng.gauss(0, DRIFT_M), rng.gauss(0, DRIFT_M), rng.gauss(0, DRIFT_M / 2)]
        self.position_on = self.scan_on = True
        a = rng.uniform(0, 2 * pi)
        self.lean = (LEAN * cos(a), LEAN * sin(a))
        self.lost_for = 0.0

    def position(self, tick, body, dt):
        """None while the position sensor is silent."""
        g, keep = self.rng.gauss, exp(-dt / DRIFT_S)
        kick = DRIFT_M * sqrt(1 - keep * keep)
        self.drift = [d * keep + g(0, k) for d, k in zip(self.drift, (kick, kick, kick / 2))]
        p = [a + d + g(0, NOISE["position"]) for a, d in zip(body.p, self.drift)]
        v = [a + g(0, NOISE["speed"]) for a in body.v]
        self.lost_for = 0.0 if self.position_on else self.lost_for + dt
        return Pose(tick, *p, *v, yaw_of(body.q)) if self.position_on else None

    def motion(self, body):
        """(attitude, turning rates, speed) as the controller sees them."""
        g, a = self.rng.gauss, NOISE["angle"]
        q = unit(multiply(body.q, from_rotation(g(0, a), g(0, a), g(0, a))))
        return q, [w + g(0, NOISE["rate"]) for w in body.w], \
            [v + e * self.lost_for + g(0, NOISE["speed"]) for v, e in zip(body.v, (*self.lean, 0.0))]

    def motor_speeds(self, body):
        return [max(0.0, r * (1 + self.rng.gauss(0, NOISE["rpm"]))) for r in body.rpm]

    def height(self, body, floor):
        return max(0.0, body.p[2] - floor + self.rng.gauss(0, NOISE["height"]))

    def scan(self, tick, body, district, obstacles, visibility, full):
        """The distance sensor. In fog it sees less far, loses beams, and only estimates its own reach."""
        reach = min(full, visibility)
        hits, lose = [], 0.01 + 0.1 * (1 - reach / full)
        for dx, dy in cast(district, obstacles, *body.p, reach):
            keep, noise = self.rng.random() >= lose, self.rng.gauss(0, NOISE["range"])
            if keep:
                f = max(0.0, 1 + noise / max(0.1, hypot(dx, dy)))
                hits.append((dx * f, dy * f))
        usable = reach * (1 + self.rng.gauss(0, 0.02))
        return Scan(tick, usable, tuple(hits)) if self.scan_on else None
