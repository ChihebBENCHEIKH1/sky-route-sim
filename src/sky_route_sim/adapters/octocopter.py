"""Turns a MotionIntent into eight motor speeds, and notices from the measured speeds when a motor fails."""
import json
from math import atan2, cos, exp, hypot, pi, radians, sqrt, tan

from ..allocation import effect_rows
from ..config import AIR, G, ROOT, limits
from ..intent import Capabilities, Health, Kind, MotionIntent
from ..quat import rotate, up, yaw_of

SPEED_GAIN, SPEED_SUM, WIND_SHARE = 1.7, 0.7, 4.0     # velocity loop; WIND_SHARE is the most the sum may add, in m/s2
RISE_GAIN, RISE_SUM = 3.0, 1.5
ANGLE_GAIN, RATE_GAIN = 5.5, 15.0
YAW_GAIN, YAW_RATE_GAIN, YAW_SPEED = 2.0, 4.0, radians(60)
YAW_SHARE = 0.25              # of the turning moment the rotors would give if all of them turned the nose the same way
WIND_AVERAGE_S = 1.0
PROBE = 0.6                   # a silent motor keeps being asked for this share, or its fault could never be confirmed
COMMANDS_PER_S = 50
DOUBTFUL = 0.6                # below this the speed is no longer explained by a slow motor or noise
CHECK_ABOVE_RPM = 1500        # slower motors say too little about their health


class Allocator:
    """Splits lift and turning moments over the motors that still work."""

    def __init__(self, v):
        self.rows, self.n = effect_rows(v), v.motors
        self.top = v.thrust_to_weight * v.mass_kg * G / v.motors
        self._inverse = {}

    def _pseudo_inverse(self, free, n):
        """Columns: motor thrusts for one unit of lift, roll, pitch (and yaw when n is 4), with the least effort."""
        key = free, n
        if key not in self._inverse:
            b = [[row[i] for i in free] for row in self.rows[:n]]
            m = [[sum(x * y for x, y in zip(p, q)) for q in b] + [1.0 if j == i else 0.0 for j in range(n)] for i, p in enumerate(b)]
            for i in range(n):
                k = max(range(i, n), key=lambda r: abs(m[r][i]))
                m[i], m[k] = m[k], m[i]
                if abs(m[i][i]) < 1e-9:
                    self._inverse[key] = None
                    return None
                m[i] = [x / m[i][i] for x in m[i]]
                for r in range(n):
                    if r != i:
                        m[r] = [x - m[r][i] * y for x, y in zip(m[r], m[i])]
            self._inverse[key] = [[sum(b[k][j] * m[k][n + c] for k in range(n)) for c in range(n)] for j in range(len(free))]
        return self._inverse[key]

    def _try(self, want, top):
        """Exact thrusts, or None. Motors at their limit stay there and the others share the rest."""
        n, f, free, rest = len(want), [0.0] * self.n, tuple(i for i in range(self.n) if top[i] > 0), list(want)
        while len(free) >= n:
            inv = self._pseudo_inverse(free, n)
            if inv is None:
                return None
            worst, by = -1, 1e-9
            for i, row in zip(free, inv):
                x = sum(a * b for a, b in zip(row, rest))
                over = max(-x, x - top[i])
                if over > by:
                    worst, by = i, over
                f[i] = min(top[i], max(0.0, x))
            if worst < 0:
                return f
            free = tuple(i for i in free if i != worst)
            rest = [r - row[worst] * f[worst] for r, row in zip(rest, self.rows)]
        return None

    def solve(self, want, strength):
        """(thrust per motor, whether it is exact). Short of strength it gives up the heading first, then lift, then turning speed."""
        top = [self.top * s for s in strength]
        lift, roll, pitch, yaw = want
        f = self._try(want, top)
        if f:
            return f, True
        for some in (0.3, 0.0):
            f = self._try((lift, roll, pitch, some * yaw), top)
            if f:
                return f, False
        for turn in (1.0, 0.6, 0.3):
            for share in (1.0, 0.93, 0.86, 0.78, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2):
                f = self._try((lift * share, roll * turn, pitch * turn), top)
                if f:
                    return f, False
        return [min(t, lift / self.n) for t in top], False


class Octocopter:
    def __init__(self, v):
        lim = limits()
        self.vehicle, self.lim = v, lim
        self.capabilities = Capabilities(True, v.arm_m + v.rotor_radius_m, G * tan(radians(lim.tilt_deg)), lim.route_clearance_m)
        self.allocator = Allocator(v)
        self.per_newton = v.max_rpm ** 2 / self.allocator.top
        self.table = json.loads((ROOT / "config/controllability.json").read_text())
        self.intent = MotionIntent(Kind.STILL)
        self.sum, self.slope = [0.0, 0.0, 0.0], [0.0, 0.0]
        self.yaw = None
        self.rpm = [0.0] * v.motors             # last command
        self.expected = [0.0] * v.motors        # what healthy motors would be doing now
        self.ratio = [1.0] * v.motors
        self.bad = [[0.0, 0.0] for _ in range(v.motors)]
        self.weak, self.lost = set(), set()
        self.effort = 0.0                       # tilt needed against the wind alone, as a share of the tilt limit
        self._push, self._slow_v = [0.0, 0.0], None
        self.used_wh = 0.0

    @property
    def health(self):
        if len(self.lost) > 2 or (self.lost and not self.table[",".join(map(str, sorted(self.lost)))]["controllable"]):
            return Health.UNCONTROLLABLE
        return Health.LOST if self.lost else Health.WEAK if self.weak else Health.OK

    @property
    def cut(self):
        return self.intent.kind is Kind.CUT

    def command(self, intent):
        if self.cut:                  # power off is for good
            return
        step = intent.vx - self.intent.vx, intent.vy - self.intent.vy
        smooth = hypot(*step) < 0.1   # a steady change is flown ahead of time, a jump is left to the speed loop
        self.slope = [s * COMMANDS_PER_S if smooth else 0.0 for s in step]
        self.intent = intent

    def _watch_motors(self, measured, dt):
        """A healthy motor follows its command with a known delay. One that does not is failing."""
        lim, k = self.lim, 1 - exp(-dt / self.vehicle.motor_lag_s)
        for i, now in enumerate(measured):
            self.expected[i] += (self.rpm[i] - self.expected[i]) * k
            if i in self.lost or self.expected[i] < CHECK_ABOVE_RPM:
                continue
            ratio = now / self.expected[i]
            self.ratio[i] += (ratio - self.ratio[i]) * min(1.0, dt / 0.01)
            for n, limit in enumerate((lim.motor_weak_ratio, lim.motor_lost_ratio)):     # weak must last longer: a dying motor is weak first
                self.bad[i][n] = self.bad[i][n] + dt if ratio < limit else 0.0
            if self.bad[i][1] >= lim.motor_fault_s:
                self.lost.add(i)
                self.weak.discard(i)
            elif self.bad[i][0] >= lim.motor_weak_s:
                self.weak.add(i)

    def control(self, q, w, v, measured_rpm, dt):
        """Called 200 times a second with measured values. Returns the speed for each motor."""
        car, intent = self.vehicle, self.intent
        self._watch_motors(measured_rpm, dt)
        self.used_wh += sum((r / car.max_rpm) ** 3 for r in measured_rpm) * self._full_power() * dt / 3600
        if intent.kind in (Kind.STILL, Kind.CUT):
            self.rpm, self.sum, self.effort = [0.0] * car.motors, [0.0, 0.0, 0.0], 0.0
            return self.rpm
        top = tan(radians(self.lim.emergency_tilt_deg if intent.emergency else self.lim.tilt_deg)) * G
        ex, ey, ez = intent.vx - v[0], intent.vy - v[1], intent.vz - v[2]
        ax, ay = SPEED_GAIN * ex + self.sum[0] + self.slope[0], SPEED_GAIN * ey + self.sum[1] + self.slope[1]
        a = hypot(ax, ay)
        if a <= top:                  # while the tilt is at its limit the sum would only wind up
            self.sum[0] += SPEED_SUM * ex * dt
            self.sum[1] += SPEED_SUM * ey * dt
            s = hypot(self.sum[0], self.sum[1])
            if s > WIND_SHARE:
                self.sum[0], self.sum[1] = self.sum[0] * WIND_SHARE / s, self.sum[1] * WIND_SHARE / s
        else:
            ax, ay = ax * top / a, ay * top / a
        self.sum[2] = max(-3.0, min(3.0, self.sum[2] + RISE_SUM * ez * dt))
        az = max(-4.0, min(4.0, RISE_GAIN * ez + self.sum[2])) + G
        self._feel_wind(ax, ay, v, dt)

        n = sqrt(ax * ax + ay * ay + az * az)
        now = yaw_of(q)
        self.yaw = now if self.yaw is None else self.yaw
        step = (intent.yaw - self.yaw + pi) % (2 * pi) - pi
        self.yaw += max(-YAW_SPEED * dt, min(YAW_SPEED * dt, step))
        # Tilt and heading are corrected apart: a wrong heading must never lean the drone the wrong way.
        gx, gy, gz = rotate((q[0], -q[1], -q[2], -q[3]), (ax / n, ay / n, az / n))        # where to point, seen from the drone
        side = hypot(gx, gy)
        lean = ANGLE_GAIN * (atan2(side, gz) / side if side > 1e-9 else 1.0)
        off = (self.yaw - now + pi) % (2 * pi) - pi
        ix, iy, iz = car.inertia_kgm2
        tx = ix * RATE_GAIN * (-lean * gy - w[0]) + (iz - iy) * w[1] * w[2]
        ty = iy * RATE_GAIN * (lean * gx - w[1]) + (ix - iz) * w[2] * w[0]
        tz = iz * YAW_RATE_GAIN * (max(-YAW_SPEED, min(YAW_SPEED, YAW_GAIN * off)) - w[2])
        most = YAW_SHARE * car.torque_per_thrust_m * car.mass_kg * G
        tz = max(-most, min(most, tz))
        zx, zy, zz = up(q)
        lift = max(0.0, car.mass_kg * (ax * zx + ay * zy + az * zz))
        strength = [self._strength(i) for i in range(car.motors)]
        f, _ = self.allocator.solve((lift, tx, ty, tz), strength)
        self.rpm = [min(car.max_rpm, sqrt(x / s * self.per_newton)) if s else 0.0 if i in self.lost else PROBE * car.max_rpm
                    for i, (x, s) in enumerate(zip(f, strength))]
        return self.rpm

    def _strength(self, i):
        """Thrust a motor can give right now. Used at once, long before the fault is certain enough to report."""
        r = self.ratio[i]
        if i in self.lost or r < self.lim.motor_lost_ratio:
            return 0.0
        return r * r if i in self.weak or r < DOUBTFUL else 1.0

    def _feel_wind(self, ax, ay, v, dt):
        """Averages the push that goes into holding speed, without the part that changes the speed."""
        k = min(1.0, dt / WIND_AVERAGE_S)
        self._slow_v = self._slow_v or list(v[:2])
        for i, a in enumerate((ax, ay)):
            self._push[i] += (a - self._push[i]) * k
            self._slow_v[i] += (v[i] - self._slow_v[i]) * k
        load = [p - (now - slow) / WIND_AVERAGE_S for p, now, slow in zip(self._push, v, self._slow_v)]
        self.effort = hypot(*load) / self.capabilities.braking

    def _full_power(self):
        """Watts for all motors at full speed, shared per motor."""
        car = self.vehicle
        disc = pi * car.rotor_radius_m ** 2
        return self.allocator.top ** 1.5 / sqrt(2 * AIR * disc) / car.propulsion_efficiency

    @property
    def battery(self):
        return max(0.0, 1 - self.used_wh / self.vehicle.battery_wh)
