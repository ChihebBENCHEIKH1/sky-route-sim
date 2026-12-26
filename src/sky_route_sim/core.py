"""The safety layer. Runs 50 times a second and is the only part that decides how a vehicle moves.

It knows the map, the limits, the last measured values and how old they are. It does not know the
true motion, which vehicle it steers, or what the fault injector is doing.
"""
from math import atan2, cos, hypot, inf, isfinite, pi, sin, sqrt

from .geometry import to_segment
from .intent import TICKS, Health, Kind, MotionIntent, Order, Report
from .route import RouteGrid
from .states import FINAL, RANK, Conditions, State, Wait, decide

RATE = 50
HEADINGS = [2 * pi * k / 72 for k in range(72)]
SPEED_UP = 2.0                # metres per second squared, when getting faster
SIDE = 0.5                    # extra metres before an obstacle beside the route counts
_shared = {}                  # route tables take a moment to build and never change for one map


class MissionRefused(ValueError):
    pass


def stop_distance(speed, braking, lim):
    return speed * lim.reaction_s + speed * speed / (2 * braking)


def safe_speed(usable, braking, lim):
    """The speed at which the vehicle still stops [clearance] before something it can just see."""
    room, t = max(0.0, usable - lim.clearance_m), lim.reaction_s
    return braking * (sqrt(t * t + 2 * room / braking) - t)


def turn(a, b):
    """Smallest angle between two directions."""
    return abs((a - b + pi) % (2 * pi) - pi)


class Track:
    """A route, and how far along it we are."""

    def __init__(self, points):
        self.points = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
        if len(self.points) == 1:
            self.points *= 2
        self.at = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.at.append(self.at[-1] + hypot(b[0] - a[0], b[1] - a[1]))
        self.length, self.s = self.at[-1], 0.0

    def point(self, s):
        s = max(0.0, min(self.length, s))
        for i in range(len(self.points) - 1):
            if s <= self.at[i + 1]:
                a, b, run = self.points[i], self.points[i + 1], self.at[i + 1] - self.at[i]
                t = (s - self.at[i]) / run if run else 0.0
                return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        return self.points[-1]

    def advance(self, x, y, window=25.0):
        """Moves along to the closest point, never backwards."""
        best, where = inf, self.s
        for i in range(len(self.points) - 1):
            if self.at[i + 1] < self.s or self.at[i] > self.s + window:
                continue
            (ax, ay), (bx, by), run = self.points[i], self.points[i + 1], self.at[i + 1] - self.at[i]
            t = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (run * run) if run else 0.0
            s = max(self.s, min(self.s + window, self.at[i] + max(0.0, min(1.0, t)) * run))
            px, py = self.point(s)
            d = hypot(x - px, y - py)
            if d < best - 1e-9:
                best, where = d, s
        self.s = where
        return best

    def ahead(self, metres):
        """Corner points from here to [metres] further on."""
        end = min(self.length, self.s + metres)
        return [self.point(self.s)] + [p for p, s in zip(self.points, self.at) if self.s < s < end] + [self.point(end)]

    def speed_for_corners(self, cruise, braking):
        best = cruise
        for i in range(1, len(self.points) - 1):
            d = self.at[i] - self.s
            if 0 <= d < 40:
                a, b, c = self.points[i - 1:i + 2]
                angle = turn(atan2(b[1] - a[1], b[0] - a[0]), atan2(c[1] - b[1], c[0] - b[0]))
                corner = max(2.5, cruise * (1 - 0.45 * angle))
                best = min(best, sqrt(corner * corner + braking * d))
        return best


class SafetyCore:
    def __init__(self, district, lim, capabilities):
        self.map, self.lim, self.caps = district, lim, capabilities
        key = (district.sha256, capabilities.flies, capabilities.route_clearance_m)
        if key not in _shared:
            grid = RouteGrid(district, lim, lim.altitude_m if capabilities.flies else 0.0, capabilities.route_clearance_m)
            home = next(p for p in district.places.values() if p["kind"] == "pad")
            spots = [(p["x"], p["y"]) for p in district.places.values()]
            _shared[key] = grid, (home["x"], home["y"]), grid.field([(home["x"], home["y"])]), grid.field(spots)
        self.grid, self.home, self._to_home, self._to_site = _shared[key]
        self.state, self.reason = State.PREFLIGHT, "no mission"
        self.mission = self.track = self.pose = self.scan = self.beat = None
        self.legs, self.leg = [], 0
        self.vehicle = Report()
        self.stay = None              # the point to hover over
        self._since = {}
        self._heading = None          # last direction chosen around an obstacle
        self._emergency = self._straining = self._foggy = False
        self._speed = self._mark = self._yaw = 0.0
        self.sight = self._quick = self._slow = lim.sensor_range_m
        self._wait_calm = lim.calm_s / 2
        self.nearest = self.fence_margin = inf
        self.tick, self._avoided = 0, -TICKS

    # ---- what comes in

    def offer(self, mission):
        """Takes a mission after checking it again. The planner's own checks are not trusted."""
        if self.state is not State.PREFLIGHT:
            raise MissionRefused("already in the air")
        start, legs = self.home, []
        if not mission.steps:
            raise MissionRefused("no steps")
        for s in mission.steps:
            if not (isfinite(s.x) and isfinite(s.y)) or max(abs(s.x), abs(s.y)) > self.lim.waypoint_m:
                raise MissionRefused(f"{s.name} is outside the limits")
            path = self.grid.path(start, (s.x, s.y))
            if path is None:
                raise MissionRefused(f"no safe route to {s.name}")
            legs.append(path)
            start = (s.x, s.y)
        self.mission, self.legs, self.leg, self.track = mission, legs, 0, Track(legs[0])

    def withdraw(self):
        if self.state is State.PREFLIGHT:
            self.mission = self.track = None

    def hear(self, beat):
        if self.mission and beat.mission_id == self.mission.id:
            self.beat = beat

    def see(self, scan):
        """Keeps a quick and a slow average of the sight. When fog closes in, their gap tells what is left a second from now."""
        gone = min(1.0, (scan.tick - self.scan.tick) / TICKS) if self.scan else 1.0
        self._quick += (scan.usable_m - self._quick) * min(1.0, gone / 0.3)
        self._slow += (scan.usable_m - self._slow) * min(1.0, gone / 1.5)
        self.sight = min(self._quick, 2 * self._quick - self._slow)
        self.scan = scan

    def locate(self, pose):
        if all(isfinite(v) for v in (pose.x, pose.y, pose.z, pose.vx, pose.vy, pose.vz)):
            self.pose = pose

    def report(self, report):
        self.vehicle = report

    # ---- 50 times a second

    def step(self, tick, order=Order.NONE):
        self.tick = tick
        before = self.state
        plan = self._steer()
        c, why = self._conditions(order, plan)
        self.state, self.reason = decide(self.state, c)
        if self.reason.startswith("input"):
            self.reason = why
        if self.state is not before:
            self._enter(before)
            plan = self._steer()
        return self._intent(plan)

    def age(self, message):
        return inf if message is None else (self.tick - message.tick) / TICKS

    def _lasting(self, name, active):
        """Seconds something has been true without a break."""
        if not active:
            self._since.pop(name, None)
            return 0.0
        return (self.tick - self._since.setdefault(name, self.tick)) / TICKS

    def _conditions(self, order, plan):
        lim, v = self.lim, self.vehicle
        travelling = self.state in (State.CRUISE, State.SLOW, State.AVOID, State.HOLD, State.TAKEOFF, State.PREFLIGHT)
        beat, scan = self.age(self.beat), self.age(self.scan)
        thick = self._quick < (lim.clear_range_m if "blind" in self._since else lim.min_range_m) or \
            (self.scan is not None and self.scan.usable_m < 0.95 * lim.min_range_m)       # clearly too little counts at once
        blind = self._lasting("blind", scan <= lim.scan_timeout_s and thick)
        blocked = self._lasting("blocked", bool(plan and plan["blocked"]) and travelling)
        if not (plan and plan["avoid"]) or self.track.s > self._mark + 3:
            self._mark = self.track.s if self.track else 0.0
            self._since.pop("detour", None)
        detour = self._lasting("detour", bool(plan and plan["avoid"]))
        waits = [(Wait.NONE, "")]
        if beat > lim.heartbeat_timeout_s:
            waits.append((Wait.HOME if beat > lim.heartbeat_timeout_s + lim.heartbeat_hold_s else Wait.HOLD, "planner is silent"))
        if scan > lim.scan_timeout_s:
            waits.append((Wait.SITE if scan > lim.scan_timeout_s + lim.scan_hold_s else Wait.HOLD, "obstacle sensor is silent"))
        if "blind" in self._since:
            waits.append((Wait.HOME if blind > lim.fog_hold_s else Wait.HOLD, "fog is too thick"))
        if "blocked" in self._since:
            waits.append((Wait.HOME if blocked > lim.blocked_hold_s else Wait.HOLD, "way is blocked"))
        if detour > lim.blocked_hold_s:
            waits.append((Wait.HOME, "found no way around"))
        wait, why = max(waits, key=lambda w: w[0])
        calm = self._lasting("calm", self._straining and v.effort < lim.effort_clear)
        if not self._straining and v.effort > lim.effort_slow:
            self._straining, self._wait_calm = True, min(lim.calm_longest_s, self._wait_calm * 2)
        elif self._straining and calm >= self._wait_calm:      # flying slower feels calmer, so wait, and longer each time
            self._straining = False
        self._foggy = scan <= lim.scan_timeout_s and safe_speed(self.sight, self.caps.braking, lim) < lim.cruise_ms * (1.08 if self._foggy else 1.0)
        lost = self.age(self.pose) > lim.position_timeout_s
        p, up, arrived, fence, ready = self.pose, False, False, False, False
        if p and not lost:
            up = not self.caps.flies or p.z > lim.altitude_m - 2 or self.state not in (State.TAKEOFF, State.PREFLIGHT)
            speed = hypot(p.vx, p.vy)
            fence = self._leaving(p)
            ready = hypot(p.x - self.home[0], p.y - self.home[1]) < 5
            if self.track and travelling and up and self.state is not State.HOLD:
                left = hypot(p.x - self.track.points[-1][0], p.y - self.track.points[-1][1])
                last = self.leg == len(self.legs) - 1
                if last:
                    arrived = left < lim.goal_radius_m and speed < 1.0
                elif left < 4:
                    self.leg += 1
                    self.track = Track(self.legs[self.leg])
        down = v.on_ground
        if not self.caps.flies and self.state is not State.LAND_NOW:      # wheels always touch the ground: being there counts
            down = down and bool(p and self.track) and hypot(p.x - self.track.points[-1][0], p.y - self.track.points[-1][1]) < 1.5
        battery = 2 if v.battery < lim.battery_land else 1 if v.battery < lim.battery_rtl else 0
        if plan and plan["avoid"]:
            self._avoided = self.tick
        avoid = self.tick - self._avoided < TICKS              # for a second after the last sight of it, so the state does not flicker
        c = Conditions(wait, v.health, battery, order, lost, fence, self._straining or self._foggy, avoid,
                       self.mission is not None and (ready or self.state is not State.PREFLIGHT), up, arrived, down)
        return c, why

    def _leaving(self, p):
        reach = []
        for q, v in ((p.x, p.vx), (p.y, p.vy)):
            reach.append(abs(q + (1 if v > 0 else -1) * stop_distance(abs(v), self.caps.braking, self.lim)))
        self.fence_margin = self.lim.fence_m - max(reach)
        return self.fence_margin < 0 or p.z > self.lim.ceiling_m

    def _enter(self, before):
        self.stay = None
        p = self.pose
        if self.state in (State.RTL, State.DIVERT) and p:
            path = (self._to_home if self.state is State.RTL else self._to_site).path_from(p.x, p.y)
            self.track = Track(path or [(p.x, p.y), (p.x, p.y)])
            self._heading = None
        elif self.state is State.LANDING:
            self.stay = self.track.points[-1]
        elif self.state is State.TAKEOFF:
            self.stay = self.home

    # ---- where to go

    def _limit(self):
        """Top speed right now."""
        lim = self.lim
        if self.age(self.scan) > lim.scan_timeout_s:
            return lim.blind_ms
        v = min(lim.cruise_ms, safe_speed(self.sight, self.caps.braking, lim))
        if self._straining:
            v = min(v, lim.slow_ms)
        if self.state is State.DIVERT:
            v = min(v, lim.divert_ms)
        return max(v, 1.0) if RANK[self.state] >= FINAL else v

    def _free(self, hits, heading, keep):
        """Metres in one direction before something comes closer than [keep]."""
        c, s, best = cos(heading), sin(heading), inf
        for dx, dy in hits:
            along, across = dx * c + dy * s, abs(dy * c - dx * s)
            if along > 0 and across < keep:
                best = min(best, along - sqrt(keep * keep - across * across))
        return best

    def _steer(self):
        """Follows the route, or finds the best direction around something that is not on the map."""
        p, lim = self.pose, self.lim
        if not (p and self.track) or self.age(p) > lim.position_timeout_s:
            return None
        track, braking = self.track, self.caps.braking
        track.advance(p.x, p.y)
        speed = hypot(p.vx, p.vy)
        fresh = self.age(self.scan) <= lim.scan_timeout_s
        hits = self.scan.hits if fresh else ()
        self.nearest = min((hypot(*h) for h in hits), default=inf) - self.caps.radius_m
        left = hypot(p.x - track.points[-1][0], p.y - track.points[-1][1])
        top = min(self._limit(), track.speed_for_corners(lim.cruise_ms, braking))
        target = track.point(track.s + max(3.0, min(8.0, speed)))
        plan = {"avoid": False, "blocked": False, "emergency": False}

        if speed > 1 and hits:
            room = self._free(hits, atan2(p.vy, p.vx), self.caps.radius_m + 1.0)
            limit = speed * 0.2 + speed * speed / (2 * braking)
            self._emergency = room < limit * (1.3 if self._emergency else 1.0)
        else:
            self._emergency = False
        if self._emergency:
            return {**plan, "blocked": True, "emergency": True, "v": (0.0, 0.0)}

        keep = self.caps.radius_m + lim.clearance_m + lim.scan_error_m
        if hits:
            look = stop_distance(speed, braking, lim) + lim.clearance_m + 6
            way = [(0.0, 0.0), (target[0] - p.x, target[1] - p.y)] + [(x - p.x, y - p.y) for x, y in track.ahead(look)[1:]]
            near = [h for h in hits if hypot(*h) < look + keep + 5]
            wide = keep + SIDE
            if any(to_segment(*h, *a, *b) < wide for h in near for a, b in zip(way, way[1:])):
                return self._around(plan, p, near, hits, keep, top)
        self._heading = None
        gx, gy = target[0] - p.x, target[1] - p.y
        d = max(hypot(gx, gy), 1e-6)
        rest = max(left, track.length - track.s)
        v = min(top, sqrt(braking * rest), 0.8 * rest)
        return {**plan, "v": (gx / d * v, gy / d * v)}

    def _around(self, plan, p, near, hits, keep, top):
        lim, track = self.lim, self.track
        wide, last = keep + SIDE, track.s
        for k in range(30):
            s = track.s + 2.0 * k
            x, y = track.point(s)
            if any(hypot(x - p.x - h[0], y - p.y - h[1]) < wide for h in near):
                last = s
        x, y = track.point(last + 6)
        goal, far = atan2(y - p.y, x - p.x), hypot(x - p.x, y - p.y)
        need = min(far, stop_distance(lim.slow_ms, self.caps.braking, lim) + 2)
        best = None
        for h in [goal, *HEADINGS]:
            free = self._free(hits, h, keep)
            if free >= need and turn(h, goal) < 2.4:
                cost = turn(h, goal) + (0.5 * turn(h, self._heading) if self._heading is not None else 0)
                if best is None or cost < best[0] - 1e-9:
                    best = cost, h, free
        if best is None:
            return {**plan, "avoid": True, "blocked": True, "v": (0.0, 0.0)}
        _, h, free = best
        self._heading = h
        v = min(top, lim.slow_ms, safe_speed(min(free, 100.0) + lim.clearance_m, self.caps.braking, lim))
        return {**plan, "avoid": True, "v": (cos(h) * v, sin(h) * v)}

    # ---- what goes out

    def _hover(self, cap=2.0):
        """Brakes, then keeps the point where it stopped."""
        p = self.pose
        if self.stay is None:
            if hypot(p.vx, p.vy) > 0.4:
                return 0.0, 0.0
            self.stay = (p.x, p.y)
        dx, dy = self.stay[0] - p.x, self.stay[1] - p.y
        d = hypot(dx, dy)
        v = min(cap, 0.8 * d)
        return (dx / d * v, dy / d * v) if d > 1e-6 else (0.0, 0.0)

    def _sink(self, height):
        lim = self.lim
        return -min(lim.descend_ms, lim.final_descend_ms + 0.5 * max(0.0, height - lim.final_height_m))

    def _level(self, target):
        return max(-self.lim.descend_ms, min(self.lim.climb_ms, target - self.pose.z))

    def _intent(self, plan):
        S, lim, flies = State, self.lim, self.caps.flies
        if self.state in (S.PREFLIGHT, S.LANDED):
            return MotionIntent(Kind.STILL)
        if self.state is S.TERMINATE:
            return MotionIntent(Kind.CUT)
        if self.age(self.pose) > lim.position_timeout_s:
            return MotionIntent(Kind.SINK, vz=self._sink(self.vehicle.height), yaw=self._yaw)
        p, emergency = self.pose, False
        height = min(p.z, self.vehicle.height) if flies else 0.0
        if self.state in (S.LANDING, S.LAND_NOW):
            vx, vy = self._hover()
            off = hypot(self.stay[0] - p.x, self.stay[1] - p.y) if self.stay else inf
            vz = self._sink(height) if off < 2.0 else 0.0
        elif self.state is S.TAKEOFF:
            vx, vy = self._hover()
            vz = self._level(lim.altitude_m)
        elif self.state is S.HOLD:
            vx, vy = self._hover()
            vz = self._level(lim.altitude_m)
            emergency = bool(plan and plan["emergency"])
        else:
            escaping = self.state in (S.RTL, S.DIVERT)
            left = hypot(p.x - self.track.points[-1][0], p.y - self.track.points[-1][1])
            if escaping and left < 1.5 and hypot(p.vx, p.vy) < 1.5 or self.stay == self.track.points[-1]:
                self.stay = self.track.points[-1]
                vx, vy = self._hover()
                vz = self._sink(height) if left < 2.0 else 0.0
            elif escaping and flies and p.z < lim.altitude_m - 4 and left > 3:
                vx, vy = self._hover()          # climb back to travelling height first
                vz = self._level(lim.altitude_m)
            else:
                self.stay = None
                vx, vy = plan["v"]
                vz = self._level(lim.altitude_m)
                emergency = plan["emergency"]
        v = hypot(vx, vy)
        top = max(self._speed, hypot(p.vx, p.vy) * 0.9) + SPEED_UP / RATE
        if v > top:
            vx, vy, v = vx * top / v, vy * top / v, top
        self._speed = v
        if v > 1.0:
            self._yaw = atan2(vy, vx)
        return MotionIntent(Kind.MOVE, vx, vy, vz if flies else 0.0, self._yaw, emergency)

    def status(self):
        return {"state": self.state.name, "reason": self.reason, "heartbeat_age": min(99.0, self.age(self.beat)),
                "scan_age": min(99.0, self.age(self.scan)), "fence_margin": self.fence_margin, "nearest": min(99.0, self.nearest)}
