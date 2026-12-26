"""The octocopter as real parts: how they join, what they weigh, and what has to be made.

The main sizes come from config/octocopter.json, the file the simulator flies with. Everything else is here.
Sizes are in millimetres. The origin is the centre of mass, x points forward, y left, z up.
"""
import json
from dataclasses import dataclass
from math import cos, pi, radians, sin
from pathlib import Path

from build123d import (Align, Axis, Box, BuildSketch, Circle, Cylinder, Edge, Ellipse, Face, Keep, Part, Plane, Pos, RegularPolygon,
                       Rot, Wire, chamfer, extrude, fillet, loft, revolve, split)

V = json.loads((Path(__file__).resolve().parents[1] / "config/octocopter.json").read_text())
ARM, ROTOR, ROTOR_Z = V["arm_m"] * 1000, V["rotor_radius_m"] * 1000, V["rotor_height_m"] * 1000
BODY, GROUND, MOTORS = V["body_radius_m"] * 1000, -V["gear_height_m"] * 1000, V["motors"]
BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)
TOP = (Align.CENTER, Align.CENTER, Align.MAX)

# ---- Sizes that only matter when something is built ----
ARM_Z = 16.0                  # middle of the arm tubes
TUBE = (20.0, 1.5)            # arm: outside, wall
TUBE_START = 62.0
PLATE = 2.5
GAP = 0.2                     # between a tube and its clamp
CLAMP = (26.0, 30.0)          # along the arm, across
CLAMP_AT = (78.0, 128.0)
BOLT = 3.2
MOUNT = (46.0, 34.0)
MOTOR = (20.0, 26.0)          # radius, height
BATTERY = (168.0, 74.0, 46.0)
CHUTE = (42.0, 66.0)          # radius, height
DOME = (143.0, 60.0, 1.6)     # radius, height, wall
LEG = (12.0, 1.0)
SKID_Y, SKID_LENGTH = 165.0, 330.0
PARCEL = (170.0, 120.0, 78.0)
LIDAR = (30.0, 36.0)
BATTERY_X = -10.0             # moves the centre of mass under the middle

GRAMS = {"carbon": 1.60, "aluminium": 2.70, "plastic (ASA, printed)": 1.07, "plastic (ABS, formed)": 1.04, "rubber": 1.15}      # for each cubic centimetre
COLOURS = {"carbon": (0.05, 0.05, 0.06), "aluminium": (0.72, 0.75, 0.79), "plastic (ASA, printed)": (0.95, 0.42, 0.13), "plastic (ABS, formed)": (0.92, 0.93, 0.95), "rubber": (0.10, 0.10, 0.11),
           "motor": (0.16, 0.17, 0.20), "propeller": (0.08, 0.08, 0.09), "battery": (0.13, 0.22, 0.42), "electronics": (0.05, 0.30, 0.16),
           "parachute": (0.86, 0.12, 0.10), "sensor": (0.10, 0.10, 0.12), "parcel": (0.72, 0.53, 0.33)}
BOUGHT = {"motor": 0.105, "propeller": 0.014, "battery": 1.27, "electronics": 0.14, "parachute": 0.24, "sensor": 0.11}     # kilograms, assumed


@dataclass
class Piece:
    name: str
    shape: Part
    material: str
    kg: float = 0.0            # only for bought pieces
    spins: int = -1            # number of the motor that turns it

    @property
    def weight(self):
        return self.kg or self.shape.volume / 1000 * GRAMS[self.material] / 1000


def angle(i):
    """The same layout as src/sky_route_sim/allocation.py."""
    return 360 / MOTORS * (i + 0.5)


def around(i, shape):
    return Rot(0, 0, angle(i)) * shape


def bolt_holes(at, spread, length=200):
    """Four holes around a point on the x axis."""
    return [Pos(at + sx * spread[0] / 2, sy * spread[1] / 2, 0) * Cylinder(BOLT / 2, length) for sx in (-1, 1) for sy in (-1, 1)]


def hub_plate(top):
    z = ARM_Z + (TUBE[0] / 2 + 2 if top else -TUBE[0] / 2 - 2 - PLATE)
    with BuildSketch() as s:
        RegularPolygon(BODY, 16, major_radius=True)
    plate = extrude(s.sketch, PLATE)
    for i in range(MOTORS):
        for at in CLAMP_AT:
            for h in bolt_holes(at, (0, CLAMP[1] - 6)):
                plate -= around(i, h)
        plate -= Rot(0, 0, 360 / MOTORS * i) * Pos(104, 0, 0) * Cylinder(13, 20)      # saves weight
    plate -= Cylinder(22, 20)
    return Pos(0, 0, z) * plate


def clamp(at):
    """A block between the plates that grips the arm."""
    block = Pos(at, 0, ARM_Z) * Box(CLAMP[0], CLAMP[1], TUBE[0] + 4)
    block -= Pos(at, 0, ARM_Z) * Rot(0, 90, 0) * Cylinder(TUBE[0] / 2 + GAP, CLAMP[0] + 2)
    for h in bolt_holes(at, (0, CLAMP[1] - 6)):
        block -= h
    return block


def arm_tube():
    length = ARM + MOUNT[0] / 2 - TUBE_START
    tube = Cylinder(TUBE[0] / 2, length, align=BOTTOM) - Cylinder(TUBE[0] / 2 - TUBE[1], length, align=BOTTOM)
    return Pos(TUBE_START, 0, ARM_Z) * Rot(0, 90, 0) * tube


MOUNT_TOP = ARM_Z + TUBE[0] / 2 + 5


def motor_mount():
    """Slides over the end of the arm and carries the motor."""
    body = Pos(ARM, 0, ARM_Z) * Box(MOUNT[0], MOUNT[1], TUBE[0] + 10)
    body = fillet(body.edges().filter_by(Axis.Z), 8)
    body -= Pos(ARM, 0, ARM_Z) * Rot(0, 90, 0) * Cylinder(TUBE[0] / 2 + GAP, MOUNT[0] + 2)
    body -= Pos(ARM, 0, ARM_Z - TUBE[0]) * Box(MOUNT[0] - 14, MOUNT[1] + 2, 20)       # open below, lighter and easy to print
    for h in bolt_holes(ARM, (16, 16), 24):
        body -= Pos(0, 0, MOUNT_TOP) * h
    return body


def motor():
    r, h = MOTOR
    bell = Pos(ARM, 0, MOUNT_TOP) * Cylinder(r, h, align=BOTTOM)
    bell = chamfer(bell.edges().group_by(Axis.Z)[-1], 2.5)
    return bell + Pos(ARM, 0, MOUNT_TOP + h) * Cylinder(3, ROTOR_Z - MOUNT_TOP - h + 7, align=BOTTOM)


def propeller(clockwise):
    """Two twisted blades on a hub. The front edge of a blade stands higher, so it pushes air down."""
    turn, sections = -1 if clockwise else 1, []
    for r, chord, thick, pitch in ((8, 15, 5.0, 34), (45, 30, 3.4, 24), (105, 24, 2.2, 14), (ROTOR - 1, 9, 1.0, 9)):
        points = []
        for k in range(12):
            y, z = chord / 2 * cos(k * pi / 6), thick / 2 * sin(k * pi / 6)
            c, s = cos(radians(pitch)), sin(radians(pitch))
            points.append((r, turn * (y * c - z * s), y * s + z * c))
        sections.append(Face(Wire([Edge.make_spline(points, periodic=True)])))
    blade = loft(sections)
    prop = Cylinder(9, 9) + blade + Rot(0, 0, 180) * blade
    prop -= Cylinder(3.1, 30)
    return Pos(ARM, 0, ROTOR_Z) * prop


PLATE_TOP = ARM_Z + TUBE[0] / 2 + 2 + PLATE
PLATE_LOW = ARM_Z - TUBE[0] / 2 - 2 - PLATE


def dome():
    r, h, wall = DOME

    def half(a, b):
        with BuildSketch(Plane.XZ) as s:
            Ellipse(a, b)
        solid = revolve(split(split(s.sketch, Plane.YZ, keep=Keep.TOP), Plane.XY, keep=Keep.TOP), Axis.Z)
        return solid
    shell = half(r, h) - half(r - wall, h - wall)
    shell -= Cylinder(CHUTE[0] + 1.5, 200)
    return Pos(0, 0, PLATE_TOP) * shell


def rod(a, b, size, clearance=0.0):
    """A straight tube between two points."""
    plane = Plane(a, z_dir=tuple(q - p for p, q in zip(a, b)))
    length = sum((q - p) ** 2 for p, q in zip(a, b)) ** 0.5
    ring = Circle(size[0] / 2 + clearance) - (Circle(size[0] / 2 - size[1]) if not clearance else Circle(0.01))
    return extrude(plane * ring, length)


def legs():
    """Four legs in sockets under the lower plate, and two skids."""
    pieces = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            foot = Pos(sx * 88, sy * 92, PLATE_LOW) * Cylinder(13, 16, align=TOP)
            a, b = (sx * 88, sy * 92, PLATE_LOW - 3), (sx * 88 + sx * 14, sy * (SKID_Y - 2.2), GROUND + LEG[0] + 0.6)
            foot -= rod(a, b, LEG, GAP)
            pieces.append(Piece("Leg socket", foot, "aluminium"))
            pieces.append(Piece("Leg", rod(a, b, LEG), "carbon"))
    for sy in (-1, 1):
        start = (-SKID_LENGTH / 2, sy * SKID_Y, GROUND + LEG[0] / 2)
        pieces.append(Piece("Skid", rod(start, (SKID_LENGTH / 2, *start[1:]), LEG), "carbon"))
        for x in (-1, 1):
            cap = Pos(x * (SKID_LENGTH / 2 + 2), sy * SKID_Y, GROUND + LEG[0] / 2) * Rot(0, 90, 0) * Cylinder(LEG[0] / 2, 4)
            pieces.append(Piece("Skid cap", cap, "rubber"))
    return pieces


def boxed(size, z, radius=6, x=0.0, y=0.0):
    b = Pos(x, y, z) * Box(*size, align=TOP)
    return fillet(b.edges().filter_by(Axis.Z), radius)


def build():
    pieces = [Piece("Upper plate", hub_plate(True), "carbon"), Piece("Lower plate", hub_plate(False), "carbon")]
    block = {at: clamp(at) for at in CLAMP_AT}
    tube, mount, engine, blades = arm_tube(), motor_mount(), motor(), {c: propeller(c) for c in (True, False)}
    for i in range(MOTORS):
        pieces += [Piece("Arm clamp", around(i, block[at]), "plastic (ASA, printed)") for at in CLAMP_AT]
        pieces += [Piece("Arm", around(i, tube), "carbon"), Piece("Motor mount", around(i, mount), "plastic (ASA, printed)"),
                   Piece("Motor", around(i, engine), "motor", BOUGHT["motor"]),
                   Piece("Propeller", around(i, blades[i % 2 == 0]), "propeller", BOUGHT["propeller"], spins=i)]
    pieces.append(Piece("Dome", dome(), "plastic (ABS, formed)"))
    pieces.append(Piece("Parachute", Pos(0, 0, PLATE_TOP) * chamfer(Cylinder(*CHUTE, align=BOTTOM).edges().group_by(Axis.Z)[-1], 4), "parachute", BOUGHT["parachute"]))
    pieces.append(Piece("Flight computer", boxed((62, 84, 20), PLATE_TOP + 20, 3, x=82), "electronics", BOUGHT["electronics"]))
    pieces.append(Piece("Motor electronics", boxed((62, 84, 20), PLATE_TOP + 20, 3, x=-82), "electronics", BOUGHT["electronics"]))
    pieces.append(Piece("Battery", boxed(BATTERY, PLATE_LOW, 8, x=BATTERY_X), "battery", BOUGHT["battery"]))
    under = PLATE_LOW - BATTERY[2]
    strap = boxed((22, BATTERY[1] + 8, BATTERY[2] + 4), PLATE_LOW, 2) - boxed((30, BATTERY[1] + 0.6, BATTERY[2] + 0.3), PLATE_LOW, 0.2)
    pieces += [Piece("Battery strap", Pos(BATTERY_X + x, 0, 0) * strap, "aluminium") for x in (-52, 52)]
    pieces.append(Piece("Obstacle sensor", Pos(116, 0, PLATE_LOW) * Cylinder(*LIDAR, align=TOP), "sensor", BOUGHT["sensor"]))
    pieces += legs()
    rest = V["mass_kg"] - sum(p.weight for p in pieces)          # what the drone may still carry
    pieces.append(Piece("Parcel", boxed(PARCEL, under - 4, 4), "parcel", max(rest, 0.001)))
    return pieces


def mass_properties(pieces):
    """(kg, centre of mass in mm, inertia in kg m2 about the centre of mass). Bought pieces count as solid blocks."""
    total = sum(p.weight for p in pieces)
    c = [0.0] * 3
    for p in pieces:
        m = p.shape.center()
        for k, v in enumerate((m.X, m.Y, m.Z)):
            c[k] += p.weight * v / total
    inertia = [0.0] * 3
    for p in pieces:
        m, own = p.shape.center(), p.shape.matrix_of_inertia
        density = p.weight / p.shape.volume                       # kg for each cubic millimetre
        d = (m.X - c[0], m.Y - c[1], m.Z - c[2])
        for k in range(3):
            i, j = (k + 1) % 3, (k + 2) % 3
            inertia[k] += (own[k][k] * density + p.weight * (d[i] ** 2 + d[j] ** 2)) / 1e6
    return total, c, inertia
