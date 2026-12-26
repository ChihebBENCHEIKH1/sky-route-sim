"""Everything that goes wrong, on a fixed timetable. It changes the world and the sensors, never the software."""
from bisect import insort_right
from math import cos, exp, hypot, pi, sin, sqrt

from .intent import TICKS, Order

GUSTINESS, GUST_MEMORY_S = 0.12, 2.0      # turbulence as a share of the wind speed, assumed


def ramp(t, start, length):
    return 1.0 if length <= 0 and t >= start else max(0.0, min(1.0, (t - start) / length)) if length > 0 else 0.0


class Injector:
    KINDS = ("wind", "gust", "fog", "obstacle", "motor", "power", "planner", "scan", "position", "order")

    def __init__(self, events, rng, full_range):
        self.events = []
        for e in events:
            self.add(e)
        self.rng, self.full = rng, full_range
        self.started = set()
        self.eddy = [0.0, 0.0, 0.0]
        self.wind, self.visibility, self.obstacles = (0.0, 0.0, 0.0), 1000.0, []
        self.motors = [1.0] * 8
        self.planner, self.order = "ok", Order.NONE
        self.scan_on = self.position_on = True

    def add(self, e):
        """Also during a flight. The faults that began already keep their place in the list."""
        if e["type"] not in self.KINDS:
            raise ValueError(f"unknown fault {e['type']}")
        if e["type"] == "motor" and not (e["motor"] in range(8) and 0 <= e["thrust"] <= 1):
            raise ValueError(f"no motor {e['motor']} with thrust {e['thrust']}")
        insort_right(self.events, e, key=lambda e: e["at"])

    def update(self, tick, dt, body):
        """Returns the events that begin right now."""
        t, news = tick / TICKS, []
        wx = wy = 0.0
        sight = 1000.0
        for i, e in enumerate(self.events):
            if t < e["at"]:
                break
            new = i not in self.started
            kind = e["type"]
            if new:
                self.started.add(i)
                news.append({"tick": tick, "t": t, "event": "injected", "what": kind, **{k: v for k, v in e.items() if k not in ("at", "type")}})
            if kind == "wind":
                share = ramp(t, e["at"], e.get("ramp_s", 5))
                wx, wy = wx + e["to"][0] * share, wy + e["to"][1] * share
            elif kind == "gust":
                share = (t - e["at"]) / e["lasts_s"]
                if share < 1:
                    s = (1 - cos(2 * pi * share)) / 2
                    wx, wy = wx + e["add"][0] * s, wy + e["add"][1] * s
            elif kind == "fog":
                share = ramp(t, e["at"], e.get("ramp_s", 5))
                before = min(sight, self.full * 1.5)
                sight = before + (e["range_m"] - before) * share
            elif new and kind == "obstacle":
                self._place(e, body, news[-1])
            elif kind == "motor":
                self.motors[e["motor"]] = e["thrust"]
            elif kind == "power":
                self.motors = [0.0] * 8
            elif kind == "planner":
                self.planner = e["is"]
            elif kind == "scan":
                self.scan_on = False
            elif kind == "position":
                self.position_on = False
            elif kind == "order":
                self.order = Order[e["is"]]
        keep = exp(-dt / GUST_MEMORY_S)
        kick = GUSTINESS * hypot(wx, wy) * sqrt(1 - keep * keep)
        self.eddy = [d * keep + self.rng.gauss(0, 1) * k for d, k in zip(self.eddy, (kick, kick, kick / 2))]
        self.wind = (wx + self.eddy[0], wy + self.eddy[1], self.eddy[2])
        self.visibility = sight
        return news

    def _place(self, e, body, news):
        """An obstacle whose near side is [ahead_m] in front of the drone, [aside_m] to the left."""
        v = hypot(body.v[0], body.v[1])
        c, s = (body.v[0] / v, body.v[1] / v) if v > 0.5 else (1.0, 0.0)
        r, far, side = e["radius_m"], e["ahead_m"] + e["radius_m"] + 0.67, e.get("aside_m", 0.0)
        x, y = body.p[0] + c * far - s * side, body.p[1] + s * far + c * side
        low, high = e.get("low_m", 32.0), e.get("high_m", 48.0)
        self.obstacles.append({"polygon": [(x + r * cos(k * pi / 12), y + r * sin(k * pi / 12)) for k in range(24)], "low": low, "high": high})
        news.update({"x": x, "y": y, "low_m": low, "high_m": high})
