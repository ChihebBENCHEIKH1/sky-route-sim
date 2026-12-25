"""The border between the safety layer and a vehicle. Nothing here knows about motors or wheels."""
from dataclasses import dataclass
from enum import Enum, IntEnum

TICKS = 400                   # ticks in one second: the only clock of a flight


class Kind(Enum):
    STILL = "still"           # on the ground, no motion
    MOVE = "move"             # follow the velocity
    SINK = "sink"             # position unknown: stop by feel, then sink at vz
    CUT = "cut"               # power off, for good


class Health(IntEnum):
    OK = 0
    WEAK = 1                  # still flies as usual, should go home
    LOST = 2                  # a motor is gone, can still be steered
    UNCONTROLLABLE = 3


@dataclass(frozen=True)
class MotionIntent:
    kind: Kind
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw: float = 0.0
    emergency: bool = False   # allows the steeper emergency tilt


@dataclass(frozen=True)
class Capabilities:
    flies: bool
    radius_m: float
    braking: float            # metres per second squared, normal
    route_clearance_m: float


@dataclass(frozen=True)
class Pose:
    tick: int
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw: float = 0.0


@dataclass(frozen=True)
class Scan:
    tick: int
    usable_m: float           # how far the sensor can see right now, by its own estimate
    hits: tuple = ()          # (dx, dy) from the vehicle, in map axes


@dataclass(frozen=True)
class Heartbeat:
    tick: int
    mission_id: str


@dataclass(frozen=True)
class Report:
    """What a vehicle says about itself."""
    battery: float = 1.0
    health: Health = Health.OK
    effort: float = 0.0       # share of the normal tilt or drive limit in use, smoothed
    on_ground: bool = False
    height: float = 0.0       # from the height sensor, works without a position


class Order(IntEnum):
    NONE = 0
    LAND = 1
    TERMINATE = 2
