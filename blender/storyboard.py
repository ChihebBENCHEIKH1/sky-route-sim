"""Which seconds of which flight the video shows, and from where. Used by the 3D scene, the overlays and the checks.

A video frame always shows one row of the flight log, never a value in between, so the video cannot invent a movement.
"""
import json
from dataclasses import dataclass, field
from functools import lru_cache
from math import atan2
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FPS, LOG_HZ = 25, 50


@dataclass(frozen=True)
class Shot:
    name: str
    flight: str
    start: float               # second of the flight
    speed: float               # flight seconds for each second of video, a multiple of 0.5 (0 stands still)
    seconds: float             # of video
    eye: tuple                 # camera at the start and the end: metres ahead, left and up of the drone
    aim: tuple = ((0, 0, 0), (0, 0, 0))       # what it looks at, the same way
    lens: tuple = (32, 32)
    smooth: float = 0.8        # seconds over which the camera averages the movement
    fixed: bool = False        # eye and aim are places on the map instead
    title: str = ""
    route: bool = False        # draw the planned route
    streaks: bool = False      # make the wind visible

    @property
    def frames(self):
        return round(self.seconds * FPS)


SHOTS = [
    Shot("map", "S0", 1.0, 0, 7, ((-420, -900, 430), (-362, -276, 4)), ((40, 0, 0), (-350, -258, 2)), (30, 34), fixed=True, route=True, title="A saved map becomes local metres"),
    Shot("takeoff", "S0", 1.0, 2, 5, ((4.6, 3.2, 1.0), (-6.5, 2.0, 2.2)), ((0, 0, 0.3), (3, 0, 0)), (28, 30), smooth=0.5, title="Harbor Pad to Hilltop Clinic"),
    Shot("cruise", "S0", 63.0, 2, 8, ((-6.0, 2.6, 2.4), (-5.0, -4.2, 1.4)), ((4, 0, 0), (4, 0, 0)), (28, 28), title="Harbor Pad to Hilltop Clinic"),
    Shot("landing", "S0", 145.0, 2, 5, ((-5.0, -4.0, 2.2), (-3.4, -3.0, 0.9)), ((0, 0, -0.6), (0, 0, 0)), (28, 32), title="Harbor Pad to Hilltop Clinic"),
    Shot("gust", "S1", 49.0, 1, 8, ((5.4, -3.6, 0.7), (4.6, 4.6, 1.1)), ((0, 0, 0), (0, 0, 0)), (32, 34), smooth=2.0, streaks=True, title="Gusts from the side"),
    Shot("fog", "S2", 36.0, 5, 9, ((-5.4, 3.0, 1.9), (-3.2, 3.0, 1.0)), ((1, 0, 0), (0, 0, 0)), (28, 34), smooth=1.5, title="Fog closes in"),
    Shot("obstacle", "S3a", 43.0, 1, 9, ((-7.0, 2.2, 2.4), (-8.0, 7.5, 5.0)), ((5, -0.5, 0), (3, -1.5, 0)), (25, 26), title="Something new in the way"),
    Shot("motor", "S4b", 58.0, 1, 9, ((-3.4, -2.6, 1.7), (-2.2, 3.2, 1.6)), ((0, 0, 0), (0, 0, 0)), (32, 36), smooth=0.5, title="One motor stops"),
    Shot("divert", "S4b", 112.0, 2.5, 5, ((-6.0, 4.0, 3.0), (-3.6, 2.8, 0.9)), ((0, 0, -1.0), (0, 0, 0)), (28, 32), title="One motor stops"),
    Shot("parachute", "S4c", 59.0, 1, 10, ((4.2, 3.6, -0.8), (6.0, 5.5, 1.6)), ((0, 0, 0.5), (0, 0, 1.3)), (28, 28), smooth=0.3, title="All power is lost"),
]
END_CARD_S = 5


@dataclass
class Log:
    frames: dict
    events: list
    manifest: dict = field(repr=False)


@lru_cache(None)
def log(flight):
    folder = ROOT / "runs" / flight
    if not folder.exists():
        raise SystemExit(f"{folder} is missing. Fly first: .venv/bin/python -m sky_route_sim scenarios")
    with np.load(folder / "frames.npz") as f:
        frames = {k: f[k] for k in f.files}
    return Log(frames, [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()], json.loads((folder / "manifest.json").read_text()))


def rows(shot):
    """The row of the log for every frame of the shot. Past the end of the log the last row stays."""
    step = shot.speed * LOG_HZ / FPS
    assert step == int(step), f"{shot.name}: a frame would fall between two rows of the log"
    first = round(shot.start * LOG_HZ)
    return np.minimum(first + int(step) * np.arange(shot.frames), len(log(shot.flight).frames["t"]) - 1)


def ease(x):
    return x * x * (3 - 2 * x)


def averaged(values, at, seconds):
    """A bell-shaped average around each row, so the camera moves softly while the drone keeps its real movement."""
    reach = max(1, int(3 * seconds * LOG_HZ))
    offsets = np.arange(-reach, reach + 1)
    weight = np.exp(-0.5 * (offsets / (seconds * LOG_HZ)) ** 2)
    index = np.clip(at[:, None] + offsets, 0, len(values) - 1)
    return (values[index] * weight[None, :, None]).sum(1) / weight.sum()


@lru_cache(None)
def camera(shot):
    """(eye, aim, lens) for every frame."""
    at = rows(shot)
    k = np.linspace(0, 1, shot.frames)[:, None]
    k = ease(k)
    eye = np.array(shot.eye[0]) * (1 - k) + np.array(shot.eye[1]) * k
    aim = np.array(shot.aim[0]) * (1 - k) + np.array(shot.aim[1]) * k
    lens = (shot.lens[0] * (1 - k) + shot.lens[1] * k)[:, 0]
    if shot.fixed:
        height = np.exp(np.log(shot.eye[0][2]) * (1 - k) + np.log(shot.eye[1][2]) * k)       # an even zoom instead of a fall at the end
        share = (height - shot.eye[1][2]) / (shot.eye[0][2] - shot.eye[1][2])
        eye = np.array(shot.eye[1]) + (np.array(shot.eye[0]) - np.array(shot.eye[1])) * share
        aim = np.array(shot.aim[1]) + (np.array(shot.aim[0]) - np.array(shot.aim[1])) * share
        return eye, aim, lens
    f = log(shot.flight).frames
    middle = averaged(f["p"], at, shot.smooth)
    way = f["p"][at[-1]] - f["p"][at[0]]
    if np.hypot(*way[:2]) < 3:                              # straight up or down: use where the nose points
        w, x, y, z = f["q"][at[0]]
        way = np.array([1 - 2 * (y * y + z * z), 2 * (w * z + x * y), 0])
    a = atan2(way[1], way[0])
    ahead, left, up = np.array([np.cos(a), np.sin(a), 0]), np.array([-np.sin(a), np.cos(a), 0]), np.array([0, 0, 1.0])
    turn = np.stack([ahead, left, up])
    eye, aim = middle + eye @ turn, middle + aim @ turn
    eye[:, 2] = np.maximum(eye[:, 2], 0.5)
    return eye, aim, lens


def video_seconds():
    return sum(s.seconds for s in SHOTS) + END_CARD_S
