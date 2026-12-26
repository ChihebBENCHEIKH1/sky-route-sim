"""How the octocopter really moves: a rigid body, eight lagging motors, air drag, a parachute and the ground.

Fixed steps and plain numbers, so one seed always gives the same flight.
"""
from math import exp, sqrt

from .allocation import effect_rows
from .config import AIR, G
from .quat import from_rotation, from_yaw, multiply, rotate, unit, up, yaw_of

CHUTE_ARM_M = 0.12            # the parachute pulls above the centre of mass
SPIN_DRAG = 0.02              # newton metres per rad/s, assumed


class Body:
    def __init__(self, v, mass=1.0, drag=1.0, lag=1.0, inertia=1.0):
        """The factors make a drone that differs from the one the controller was told about."""
        self.vehicle = v
        self.mass = v.mass_kg * mass
        self.inertia = [i * inertia for i in v.inertia_kgm2]
        self.lag = v.motor_lag_s * lag
        self.drag = 0.5 * AIR * v.drag_area_m2 * drag
        self.lift = v.thrust_to_weight * v.mass_kg * G / v.motors / v.max_rpm ** 2
        self.chute_drag = v.mass_kg * G / v.parachute_descent_ms ** 2
        self.rows = effect_rows(v)
        self.p, self.v, self.q, self.w = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], (1.0, 0.0, 0.0, 0.0), [0.0, 0.0, 0.0]
        self.rpm, self.angle = [0.0] * v.motors, [0.0] * v.motors
        self.chute, self.released = 0.0, False
        self.contact, self.touchdown, self.slide = False, 0.0, 0.0

    def release_parachute(self):
        self.released = True

    def step(self, dt, rpm, health, wind, floor):
        k = 1 - exp(-dt / self.lag)
        rolls, pitches, yaws = self.rows[1], self.rows[2], self.rows[3]
        thrust = tx = ty = tz = 0.0
        for i, r in enumerate(self.rpm):
            r += (rpm[i] * sqrt(health[i]) - r) * k
            self.rpm[i] = r
            self.angle[i] += r * dt / 60.0            # in turns
            f = self.lift * r * r
            thrust += f
            tx += f * rolls[i]
            ty += f * pitches[i]
            tz += f * yaws[i]
        vx, vy, vz = self.v
        ax, ay, az = wind[0] - vx, wind[1] - vy, wind[2] - vz
        if self.released:
            self.chute = min(1.0, self.chute + dt / self.vehicle.parachute_inflate_s)
        air = sqrt(ax * ax + ay * ay + az * az)
        pull = self.chute_drag * self.chute * self.chute * air
        d = self.drag * air + pull
        zx, zy, zz = up(self.q)
        m = self.mass
        vx += (thrust * zx + d * ax) / m * dt
        vy += (thrust * zy + d * ay) / m * dt
        vz += ((thrust * zz + d * az) / m - G) * dt

        wx, wy, wz = self.w
        if self.chute:
            w, x, y, z = self.q
            bx, by, _ = rotate((w, -x, -y, -z), (pull * ax, pull * ay, pull * az))
            swing = 0.6 * self.chute
            tx += -by * CHUTE_ARM_M - swing * wx
            ty += bx * CHUTE_ARM_M - swing * wy
            tz -= 0.1 * swing * wz
        ix, iy, iz = self.inertia
        wx += (tx - SPIN_DRAG * wx - (iz - iy) * wy * wz) / ix * dt
        wy += (ty - SPIN_DRAG * wy - (ix - iz) * wz * wx) / iy * dt
        wz += (tz - SPIN_DRAG * wz - (iy - ix) * wx * wy) / iz * dt

        x, y, z = self.p[0] + vx * dt, self.p[1] + vy * dt, self.p[2] + vz * dt
        ground = floor + self.vehicle.gear_height_m
        if z <= ground and vz <= 0:
            if not self.contact:
                self.contact = True
                self.touchdown, self.slide = max(self.touchdown, -vz), max(self.slide, sqrt(vx * vx + vy * vy))     # the hardest one counts
            self.p, self.v, self.w = [x if not self.contact else self.p[0], y if not self.contact else self.p[1], ground], [0, 0, 0], [0.0, 0.0, 0.0]
            level, q = from_yaw(yaw_of(self.q)), self.q     # settles on its landing gear
            self.q = unit(tuple(a + (b - a) * min(1.0, 8 * dt) for a, b in zip(q, level)))
            return
        self.contact = False
        self.p, self.v, self.w = [x, y, z], [vx, vy, vz], [wx, wy, wz]
        self.q = unit(multiply(self.q, from_rotation(wx * dt, wy * dt, wz * dt)))
