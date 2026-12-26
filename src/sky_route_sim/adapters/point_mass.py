"""The simplest possible vehicle, flying or driving. It proves the safety core does not depend on the octocopter."""
from math import hypot, radians, tan

from ..config import G, limits
from ..intent import Capabilities, Kind, Pose

RESPONSE_S = 0.25


class PointMass:
    def __init__(self, x, y, flies=True):
        lim = limits()
        self.x, self.y, self.z, self.vx, self.vy, self.vz, self.yaw = x, y, 0.0, 0.0, 0.0, 0.0, 0.0
        self._hard = G * tan(radians(lim.emergency_tilt_deg))
        self.capabilities = Capabilities(flies, 0.67 if flies else 0.5, G * tan(radians(lim.tilt_deg)), 8.0 if flies else 6.0)

    @property
    def on_ground(self):
        return self.z <= 0 and hypot(self.vx, self.vy) < 0.2

    def pose(self, tick):
        return Pose(tick, self.x, self.y, self.z, self.vx, self.vy, self.vz, self.yaw)

    def apply(self, intent, dt):
        wx, wy, wz = intent.vx, intent.vy, intent.vz
        if intent.kind in (Kind.STILL, Kind.CUT):
            wx = wy = 0.0
            wz = -5.0 if intent.kind is Kind.CUT else 0.0
        ax, ay = (wx - self.vx) / RESPONSE_S, (wy - self.vy) / RESPONSE_S
        top = self._hard if intent.emergency else self.capabilities.braking
        scale = min(1.0, top / max(hypot(ax, ay), 1e-9))
        self.vx += ax * scale * dt
        self.vy += ay * scale * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.capabilities.flies:
            self.vz += (wz - self.vz) * min(1.0, dt / RESPONSE_S)
            self.z = max(0.0, self.z + self.vz * dt)
        self.yaw = intent.yaw
