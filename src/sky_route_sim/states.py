"""Which state follows which. A pure function, so every combination can be tested."""
from dataclasses import dataclass
from enum import Enum, IntEnum

from .intent import Health, Order


class State(Enum):
    PREFLIGHT = 0
    TAKEOFF = 1
    CRUISE = 2
    SLOW = 3
    AVOID = 4
    HOLD = 5
    LANDING = 6
    RTL = 7                   # return to launch
    DIVERT = 8                # to the nearest mapped landing place
    LAND_NOW = 9
    TERMINATE = 10
    LANDED = 11


class Wait(IntEnum):
    """What missing inputs or a blocked way ask for."""
    NONE = 0
    HOLD = 1
    HOME = 2
    SITE = 3


RANK = {State.PREFLIGHT: 0, State.TAKEOFF: 0, State.CRUISE: 0, State.SLOW: 1, State.AVOID: 1, State.HOLD: 2, State.LANDING: 3,
        State.RTL: 3, State.DIVERT: 4, State.LAND_NOW: 5, State.TERMINATE: 6, State.LANDED: 7}
FINAL = 3                     # from this rank on, the only way is up
DESCENDING = (State.LANDING, State.RTL, State.DIVERT, State.LAND_NOW, State.TERMINATE)


@dataclass(frozen=True)
class Conditions:
    wait: Wait
    motor: Health
    battery: int              # 0 fine, 1 time to go home, 2 land now
    order: Order
    position_lost: bool
    fence: bool               # about to leave the allowed area
    slow: bool
    avoid: bool
    mission: bool
    up: bool                  # at travelling height
    arrived: bool
    down: bool                # standing on something


def _wanted(c):
    if c.order is Order.TERMINATE:
        return State.TERMINATE, "terminate was ordered"
    if c.motor is Health.UNCONTROLLABLE:
        return State.TERMINATE, "cannot be steered any more"
    if c.order is Order.LAND:
        return State.LAND_NOW, "emergency stop"
    if c.position_lost:
        return State.LAND_NOW, "position lost"
    if c.battery == 2:
        return State.LAND_NOW, "battery empty"
    if c.motor is Health.LOST:
        return State.DIVERT, "motor lost"
    if c.wait is Wait.SITE:
        return State.DIVERT, "input still missing"
    if c.motor is Health.WEAK:
        return State.RTL, "motor weak"
    if c.battery == 1:
        return State.RTL, "battery low"
    if c.fence:
        return State.RTL, "fence reached"
    if c.wait is Wait.HOME:
        return State.RTL, "input still missing"
    if c.wait is Wait.HOLD:
        return State.HOLD, "input missing"
    if c.arrived:
        return State.LANDING, "arrived"
    if c.avoid:
        return State.AVOID, "obstacle ahead"
    if c.slow:
        return State.SLOW, "fog or wind"
    if not c.up:
        return State.TAKEOFF, "climbing"
    return State.CRUISE, "way is clear"


def decide(state, c):
    """(next state, reason)"""
    if state is State.LANDED:
        return state, "landed"
    if state is State.PREFLIGHT:
        trouble = c.order or c.motor or c.battery or c.wait or c.position_lost or c.fence
        if c.mission and not trouble:
            return State.TAKEOFF, "mission accepted"
        return state, "not ready" if trouble else "no mission"
    if state is State.TERMINATE:
        return (State.LANDED, "landed") if c.down else (state, "power is off")
    new, reason = _wanted(c)
    if new is not State.TERMINATE and c.down and state in DESCENDING:
        return State.LANDED, "landed"
    if RANK[state] >= FINAL and RANK[new] <= RANK[state]:
        return state, "no way back from here" if new is not state else reason
    return new, reason
