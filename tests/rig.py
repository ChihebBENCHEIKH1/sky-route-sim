"""Runs the real safety core with a simple vehicle, without the full physics."""
from math import cos, hypot, pi, sin

from sky_route_sim.adapters.point_mass import PointMass
from sky_route_sim.config import ROOT, limits
from sky_route_sim.core import SafetyCore
from sky_route_sim.geometry import distance
from sky_route_sim.intent import TICKS, Health, Heartbeat, Order, Report, Scan
from sky_route_sim.mapbuild import load_bundle
from sky_route_sim.mission import parse, validate
from sky_route_sim.scan import cast

MAP, LIM = load_bundle(ROOT / "maps/district.json"), limits()
STEP = TICKS // 50


def disc(x, y, r, low=30, high=50):
    return {"polygon": [(x + r * cos(k * pi / 8), y + r * sin(k * pi / 8)) for k in range(16)], "low": low, "high": high}


class Rig:
    def __init__(self, flies=True, command="go to Hilltop Clinic", start=None):
        home = start or (MAP.places["Harbor Pad"]["x"], MAP.places["Harbor Pad"]["y"])
        self.car = PointMass(*home, flies=flies)
        self.core = SafetyCore(MAP, LIM, self.car.capabilities)
        self.mission = validate(parse(command, MAP), command, MAP, LIM)
        self.core.offer(self.mission)
        self.tick, self.beats, self.scans, self.poses = 0, True, True, True
        self.usable, self.obstacles, self.order, self.health, self.beat_id = LIM.sensor_range_m, [], Order.NONE, Health.OK, self.mission.id
        self.battery = 1.0
        self.closest, self.states, self.top_speed, self.intent = 1e9, [], 0.0, None

    @property
    def state(self):
        return self.core.state.name

    def run(self, seconds, until=None):
        for _ in range(int(seconds * 50)):
            p = self.car
            if self.beats and self.tick % (TICKS // LIM.heartbeat_hz) == 0:
                self.core.hear(Heartbeat(self.tick, self.beat_id))
            if self.scans and self.tick % (TICKS // LIM.sensor_hz) == 0:
                self.core.see(Scan(self.tick, self.usable, cast(MAP, self.obstacles, p.x, p.y, p.z, self.usable)))
            if self.poses:
                self.core.locate(p.pose(self.tick))
            self.core.report(Report(self.battery, self.health, 0.0, p.on_ground, p.z))
            self.intent = self.core.step(self.tick, self.order)
            p.apply(self.intent, STEP / TICKS)
            self.tick += STEP
            self.top_speed = max(self.top_speed, hypot(p.vx, p.vy))
            for o in self.obstacles:
                if o["low"] <= p.z <= o["high"]:
                    self.closest = min(self.closest, distance(o["polygon"], p.x, p.y) - p.capabilities.radius_m)
            if not self.states or self.states[-1] != self.state:
                self.states.append(self.state)
            if until and until(self):
                break
        return self

    def at(self, name, within=1.0):
        q = MAP.places[name]
        return hypot(self.car.x - q["x"], self.car.y - q["y"]) <= within


def landed(r):
    return r.state == "LANDED"
