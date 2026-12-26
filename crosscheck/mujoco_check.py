"""Flies the same software on somebody else's physics, to catch mistakes the simulator and the controller share.

MuJoCo is an established open-source physics engine. Here it owns the rigid body, the place and direction of every
rotor force, gravity and the ground contact. Still shared with our own simulator: motor lag, the air drag formula and the sensors.

Run: python crosscheck/mujoco_check.py
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from math import exp, sqrt
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from sky_route_sim.config import AIR, G  # noqa: E402
from sky_route_sim.intent import TICKS  # noqa: E402
from sky_route_sim.scenario import check, load_all  # noqa: E402
from sky_route_sim.simulation import fly  # noqa: E402

# How far the two paths may be apart, in metres. S3a and S7 react to a hair: on our own physics, a drone that differs by
# 0.01 % already flies S7 1.2 m elsewhere, but S1 and S4b not even 2 mm.
LIMIT_M = {"S0": 0.2, "S1": 0.2, "S4b": 0.2, "S3a": 2.0, "S7": 2.0}
BESIDE_M = 30                # S3a: an obstacle almost in the middle may be passed left or right, so paths may differ beside it, nowhere else
SKID = 0.165


def model(v):
    """The drone as MuJoCo sees it. Rotor places are worked out here again, not taken from the flight code."""
    rotors = motors = ""
    for i in range(v.motors):
        a = np.radians(360 / v.motors * (i + 0.5))
        rotors += f'<site name="r{i}" pos="{v.arm_m * np.cos(a)} {v.arm_m * np.sin(a)} {v.rotor_height_m}"/>'
        motors += f'<motor site="r{i}" gear="0 0 1 0 0 {v.torque_per_thrust_m * (1 if i % 2 == 0 else -1)}"/>'
    foot = 0.006
    skids = "".join(f'<geom type="capsule" size="{foot}" fromto="-.165 {y} {foot - v.gear_height_m} .165 {y} {foot - v.gear_height_m}" mass="0"/>' for y in (-SKID, SKID))
    return mujoco.MjModel.from_xml_string(f"""
<mujoco><option timestep="{1 / TICKS}" gravity="0 0 -{G}" integrator="implicitfast"/>
<worldbody><geom name="ground" type="plane" size="2000 2000 1"/>
<body name="drone"><freejoint/><inertial pos="0 0 0" mass="{v.mass_kg}" diaginertia="{' '.join(map(str, v.inertia_kgm2))}"/>{skids}{rotors}</body>
</worldbody><actuator>{motors}</actuator></mujoco>""")


class MujocoBody:
    """Same questions and answers as sky_route_sim.physics.Body."""

    def __init__(self, v, **_):
        self.vehicle, self.model = v, model(v)
        self.data = mujoco.MjData(self.model)
        self.lift = v.thrust_to_weight * v.mass_kg * G / v.motors / v.max_rpm ** 2
        self.drag = 0.5 * AIR * v.drag_area_m2
        self.keep = 1 - exp(-1 / TICKS / v.motor_lag_s)
        self.rpm, self.angle = [0.0] * v.motors, [0.0] * v.motors
        self.chute, self.released, self.touchdown, self.slide = 0.0, False, 0.0, 0.0
        self.contact = False

    p = property(lambda s: s.data.qpos[:3].tolist(), lambda s, x: s.data.qpos.__setitem__(slice(0, 3), x))
    q = property(lambda s: tuple(s.data.qpos[3:7].tolist()), lambda s, x: s.data.qpos.__setitem__(slice(3, 7), x))
    v = property(lambda s: s.data.qvel[:3].tolist())
    w = property(lambda s: s.data.qvel[3:6].tolist())

    def step(self, dt, rpm, health, wind, floor):
        for i in range(len(self.rpm)):
            self.rpm[i] += (rpm[i] * sqrt(health[i]) - self.rpm[i]) * self.keep
            self.angle[i] += self.rpm[i] * dt / 60
            self.data.ctrl[i] = self.lift * self.rpm[i] ** 2
        speed = self.data.qvel[:3].copy()
        air = np.array(wind) - speed
        self.data.xfrc_applied[1, :3] = self.drag * np.linalg.norm(air) * air
        mujoco.mj_step(self.model, self.data)
        touching = self.data.ncon > 0
        if touching and not self.contact:
            self.touchdown, self.slide = max(self.touchdown, float(-speed[2])), max(self.slide, float(np.hypot(*speed[:2])))
        self.contact = touching


def furthest_apart(a, b, skip=None):
    """Largest distance from one path to the other, allowing two seconds of difference in time."""
    a, b = a["p"][::5], b["p"][::5]
    worst = 0.0
    for i, p in enumerate(a):
        if skip is not None and np.linalg.norm(p[:2] - skip) < BESIDE_M:
            continue
        near = b[max(0, i - 20): i + 21]
        if len(near):
            worst = max(worst, float(np.linalg.norm(near - p, axis=1).min()))
    return worst


def side(flight, spot):
    """Which side of the obstacle the drone was on when it was nearest: True for left."""
    p = flight.frames["p"][:, :2]
    i = int(np.linalg.norm(p - spot, axis=1).argmin())
    ahead, off = p[min(i + 25, len(p) - 1)] - p[max(i - 25, 0)], p[i] - spot
    return bool(ahead[0] * off[1] - ahead[1] * off[0] > 0)


def compare(name):
    scenario = load_all()[name]
    ours, theirs = fly(scenario), fly(scenario, body_class=MujocoBody)
    gap = max(furthest_apart(ours.frames, theirs.frames), furthest_apart(theirs.frames, ours.frames))
    note = ""
    if gap > LIMIT_M[name] and ours.manifest["obstacles"]:
        spot = np.mean(ours.manifest["obstacles"][0]["polygon"], axis=0)
        beside, gap = gap, max(furthest_apart(ours.frames, theirs.frames, spot), furthest_apart(theirs.frames, ours.frames, spot))
        note = f" ({beside:.1f} m beside the obstacle, passed on {'opposite sides' if side(ours, spot) != side(theirs, spot) else 'the SAME side'})"
        if side(ours, spot) == side(theirs, spot):
            gap = beside
    problems = check(scenario, theirs)
    if ours.result["states"] != theirs.result["states"]:
        problems.append(f"other states: {theirs.result['states']}")
    if gap > LIMIT_M[name]:
        problems.append(f"paths are {gap:.2f} m apart")
    return name, gap, note, ours.result["touchdown_ms"], theirs.result["touchdown_ms"], theirs.result["states"], problems


if __name__ == "__main__":
    failed = 0
    with ProcessPoolExecutor(len(LIMIT_M)) as pool:
        for name, gap, note, a, b, states, problems in pool.map(compare, LIMIT_M):
            failed += bool(problems)
            print(f"{'FAIL' if problems else 'ok  '} {name:4} paths at most {gap:4.2f} m apart{note}, touchdown {a:.2f} and {b:.2f} m/s, {' > '.join(states[1:])}")
            for p in problems:
                print("         ", p)
    raise SystemExit(failed > 0)
