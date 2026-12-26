"""One whole flight, in lockstep: physics 400 times a second, motor control 200, safety layer 50, obstacle sensor 10."""
import hashlib
import random
import time
from collections import deque
from dataclasses import dataclass, field
from math import cos, hypot, inf, sin

from .adapters.octocopter import Octocopter
from .config import ROOT, limits, vehicle
from .core import MissionRefused, SafetyCore
from .faults import Injector
from .geometry import distance
from .intent import TICKS, Health, Kind, Order, Report
from .mapbuild import load_bundle
from .physics import Body
from .planner import Planner
from .sensors import Sensors
from .states import State
from .telemetry import Recorder, digest

DT = 1 / TICKS
FAST, SLOW = 2, TICKS // 50           # ticks between two rounds of motor control and of the safety layer
AFTER_LANDING_S, LONGEST_S = 2.0, 420.0
_maps = {}


@dataclass
class Run:
    frames: dict
    events: list
    manifest: dict
    result: dict = field(default_factory=dict)


@dataclass
class Now:
    """A flight while it happens."""
    log: Recorder
    events: list
    route: list
    core: SafetyCore
    faults: Injector
    ground: object
    body: Body
    worst: dict                          # the largest speed, the closest obstacle and so on, up to now
    floor: float = 0.0                   # height of whatever is below

    def result(self):
        x, y, _ = self.body.p
        places = {n: hypot(x - p["x"], y - p["y"]) for n, p in self.ground.places.items()}
        nearest = min(places, key=places.get)
        return {**{k: (None if v in (inf, -inf) else v) for k, v in self.worst.items()}, "end_state": self.core.state.name,
                "seconds": len(self.log.rows["t"]) / 50, "states": [State.PREFLIGHT.name] + [e["what"] for e in self.events if e["event"] == "state"],
                "touchdown_ms": self.body.touchdown, "slide_ms": self.body.slide, "landed_at": nearest, "landing_error_m": places[nearest],
                "on_roof": self.floor > 0, "refused": [e["reason"] for e in self.events if e["event"] == "refused"],
                "max_height": max(p[2] for p in self.log.rows["p"]), "chute_open": self.body.chute}


def code_hash():
    h = hashlib.sha256()
    for f in sorted((ROOT / "src").rglob("*.py")) + sorted((ROOT / "config").glob("*.json")):
        h.update(f.read_bytes())
    return h.hexdigest()


def district(path):
    if path not in _maps:
        _maps[path] = load_bundle(ROOT / path)
    return _maps[path]


def fly(scenario, seed=None, vary=0.0, pauses=False, body_class=Body):
    """Flies one scenario to its end. [vary] changes mass, drag, motor lag and inertia by up to that share, without telling the controller."""
    seed = scenario.get("seed", 1) if seed is None else seed
    now = deque(flight(scenario, seed, vary, pauses, body_class), maxlen=1)[0]
    frames, ground, result = now.log.frames(), now.ground, now.result()
    manifest = {"version": 1, "scenario": scenario["id"], "title": scenario["title"], "command": scenario["command"], "seed": seed, "vary": vary,
                "rate_hz": 50, "ticks_per_s": TICKS, "axes": "x east, y north, z metres above ground", "quaternion": "w, x, y, z",
                "anchor": ground.bundle["anchor"], "map_sha256": ground.sha256, "code_sha256": code_hash(), "sha256": digest(frames, now.events),
                "states": [s.name for s in State], "route": now.route, "obstacles": now.faults.obstacles, "vehicle": vars(vehicle()), "result": result}
    return Run(frames, now.events, manifest, result)


def flight(scenario, seed, vary=0.0, pauses=False, body_class=Body):
    """The flight itself, 50 pauses a second. Whoever watches gets the same [Now] each time, and may add faults to it."""
    dice = {name: random.Random(f"{seed}/{name}") for name in ("body", "sensors", "faults")}    # one stream each, so they never shift each other
    odd = random.Random()                                                                       # real pauses only, never used for the flight
    lim, car, ground = limits(), vehicle(), district(scenario.get("map", "maps/district.json"))
    factors = {k: 1 + dice["body"].uniform(-vary, vary) for k in ("mass", "drag", "lag", "inertia")}
    body, copter, sensors = body_class(car, **factors), Octocopter(car), Sensors(dice["sensors"])
    core = SafetyCore(ground, lim, copter.capabilities)
    planner = Planner(scenario["command"], ground, lim, scenario.get("answer"))
    faults = Injector(scenario.get("events", []), dice["faults"], lim.sensor_range_m)
    body.p = [*core.home, car.gear_height_m]
    body.contact = True
    body.q = (cos(0.35), 0.0, 0.0, sin(0.35))

    m = {"top_speed": 0.0, "closest_obstacle": inf, "closest_wall": inf, "path_error": 0.0, "crash": None, "top_tilt_effort": 0.0,
         "chute_after": None}
    now = Now(Recorder(), [], [], core, faults, ground, body, m)
    log, events = now.log, now.events
    rpm, cut_at, landed_at, beat_every = [0.0] * 8, None, None, TICKS // lim.heartbeat_hz
    state, reason, health, floor, near = core.state, core.reason, Health.OK, 0.0, []
    failed_at = None

    def tell(tick, event, what, **more):
        events.append({"tick": tick, "t": tick / TICKS, "event": event, "what": what, **more})

    for tick in range(int(LONGEST_S * TICKS)):
        if tick % SLOW == 0:
            if pauses and odd.random() < 0.02:
                time.sleep(odd.random() * 0.004)
            x, y, z = body.p
            news = faults.update(tick, SLOW * DT, body)
            events += news
            for e in news:
                if e["what"] in ("motor", "power"):
                    failed_at = e["t"]
            sensors.scan_on, sensors.position_on = faults.scan_on, faults.position_on
            near = ground.buildings_near(x, y, 45)
            under = [b["height"] for b in near if distance(b["polygon"], x, y) == 0]
            roof = max(under, default=0.0)
            floor = now.floor = roof if z > roof - 1.0 else 0.0
            wall = min((distance(b["polygon"], x, y) for b in near if b["height"] > z - 0.3 and b["height"] != floor), default=inf)
            block = min((distance(o["polygon"], x, y) for o in faults.obstacles if o["low"] <= z <= o["high"]), default=inf)
            hull = copter.capabilities.radius_m
            m["closest_wall"], m["closest_obstacle"] = min(m["closest_wall"], wall - hull), min(m["closest_obstacle"], block - hull)
            if min(wall, block) < hull and not m["crash"]:
                m["crash"] = {"t": tick / TICKS, "into": "wall" if wall < block else "obstacle", "speed": hypot(*body.v[:2])}
                tell(tick, "crash", m["crash"]["into"], speed=m["crash"]["speed"])

            mission, beat, refusal = planner.work(tick, faults.planner) if tick % beat_every == 0 else (None, None, None)
            if refusal:
                tell(tick, "refused", "mission", reason=refusal)
            if mission:
                try:
                    core.offer(mission)
                    now.route = [[[round(a, 3) for a in p] for p in leg] for leg in core.legs]
                    tell(tick, "accepted", "mission", steps=[s.name for s in mission.steps])
                except MissionRefused as e:
                    tell(tick, "refused", "mission", reason=str(e))
            if beat:
                core.hear(beat)
            if tick % (TICKS // lim.sensor_hz) == 0:
                scan = sensors.scan(tick, body, ground, faults.obstacles, faults.visibility, lim.sensor_range_m)
                if scan:
                    core.see(scan)
            pose = sensors.position(tick, body, SLOW * DT)
            if pose:
                core.locate(pose)
            core.report(Report(copter.battery, copter.health, copter.effort, body.contact, sensors.height(body, floor)))
            order = Order.LAND if planner.stop else faults.order
            intent = core.step(tick, order)
            copter.command(intent)
            if copter.health is not health:
                health = copter.health
                tell(tick, "detected", "motor", health=health.name, lost=sorted(copter.lost), weak=sorted(copter.weak))
            if (core.state, core.reason) != (state, reason):
                if core.state is not state:
                    tell(tick, "state", core.state.name, was=state.name, reason=core.reason)
                state, reason = core.state, core.reason
            if copter.cut and cut_at is None:
                cut_at = tick
            if cut_at is not None and not body.released and tick - cut_at >= car.parachute_delay_s * TICKS and not body.contact:
                body.release_parachute()
                m["chute_after"] = tick / TICKS - failed_at if failed_at is not None else None
                tell(tick, "parachute", "released")

            speed = hypot(body.v[0], body.v[1])
            m["top_speed"] = max(m["top_speed"], speed)
            off = 0.0
            if core.track and state in (State.CRUISE, State.SLOW, State.RTL, State.DIVERT):
                px, py = core.track.point(core.track.s)
                off = hypot(x - px, y - py)
                if state in (State.CRUISE, State.SLOW):
                    m["path_error"] = max(m["path_error"], off)
            m["top_tilt_effort"] = max(m["top_tilt_effort"], copter.effort)
            s = core.status()
            log.add(tick=tick, t=tick / TICKS, p=list(body.p), v=list(body.v), q=body.q, w=list(body.w),
                    est_p=(core.pose.x, core.pose.y, core.pose.z), est_v=(core.pose.vx, core.pose.vy, core.pose.vz),
                    want_v=(intent.vx, intent.vy, intent.vz), want_yaw=intent.yaw, rpm_cmd=rpm, rpm=list(body.rpm), turns=list(body.angle),
                    motor=list(faults.motors), wind=faults.wind, visibility=faults.visibility, usable=core.scan.usable_m if core.scan else 0.0,
                    state=state.value, health=int(health), heartbeat_age=s["heartbeat_age"], scan_age=s["scan_age"],
                    fence_margin=min(999.0, s["fence_margin"]), nearest=min(99.0, wall - hull, block - hull), height=z - floor,
                    path_error=off, battery=copter.battery, chute=body.chute, emergency=int(intent.emergency))
            yield now
            if state is State.LANDED and landed_at is None:
                landed_at = tick
            if landed_at is not None and tick - landed_at >= AFTER_LANDING_S * TICKS:
                break
            if state is State.PREFLIGHT and tick > 20 * TICKS:
                break                      # nothing will fly
        if tick % FAST == 0:
            q, w, v = sensors.motion(body)
            rpm = copter.control(q, w, v, sensors.motor_speeds(body), FAST * DT)
        body.step(DT, rpm, faults.motors, faults.wind, floor)
