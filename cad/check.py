"""Asks the CAD model what a picture cannot answer: do the parts fit, is it balanced, and is it the drone the simulator flies?

Run: cad/.venv/bin/python cad/check.py
"""
import sys
import tempfile
from math import dist, pi
from pathlib import Path

from build123d import Box, Compound, Cylinder, Pos, export_step, import_step

import octocopter as cad

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from sky_route_sim.allocation import motor_positions, spins  # noqa: E402
from sky_route_sim.config import G, vehicle  # noqa: E402

CARBON_STIFFNESS = 70_000     # newtons per square millimetre, a common tube, assumed


def apart(a, b, reach=0.0):
    return any(getattr(a.max, k) + reach < getattr(b.min, k) or getattr(b.max, k) + reach < getattr(a.min, k) for k in "XYZ")


def collisions(pieces, boxes):
    found = []
    for i, a in enumerate(pieces):
        for j in range(i + 1, len(pieces)):
            if not apart(boxes[i], boxes[j]):
                shared = a.shape & pieces[j].shape
                volume = shared.volume if shared else 0
                if volume > 1:
                    found.append(f"{a.name} / {pieces[j].name}: {volume:.0f} mm3")
    return found


def loose(pieces, boxes, reach=0.6):
    """Pieces that no chain of touching parts connects to the first one."""
    waiting, new = set(range(1, len(pieces))), [0]
    while new:
        a = new.pop()
        for b in list(waiting):
            if not apart(boxes[a], boxes[b], reach) and pieces[a].shape.distance_to(pieces[b].shape) <= reach:
                waiting.remove(b)
                new.append(b)
    return [pieces[i].name for i in waiting]


def main():
    v, pieces = vehicle(), cad.build()
    boxes = [p.shape.bounding_box() for p in pieces]
    kg, centre, inertia = cad.mass_properties(pieces)
    parcel = next(p for p in pieces if p.name == "Parcel")
    block = Pos(30, 40, 50) * Box(10, 20, 30)
    own = block.matrix_of_inertia
    disc = cad.around(0, Pos(cad.ARM, 0, cad.ROTOR_Z) * Cylinder(cad.ROTOR, 14))
    clear = min(disc.distance_to(p.shape) for p in pieces if p.spins < 0 and p.name not in ("Motor", "Parcel"))
    hubs = {p.spins: p.shape.bounding_box().center() for p in pieces if p.spins >= 0}
    outer, inner = cad.TUBE[0], cad.TUBE[0] - 2 * cad.TUBE[1]
    push, reach = v.thrust_to_weight * v.mass_kg * G / v.motors, cad.ARM - cad.CLAMP_AT[1]
    bend = push * reach ** 3 / (3 * CARBON_STIFFNESS * pi / 64 * (outer ** 4 - inner ** 4))
    with tempfile.TemporaryDirectory() as folder:
        path = f"{folder}/whole.step"
        export_step(Compound(children=[p.shape for p in pieces]), path)
        again = import_step(path).volume
    volume = sum(p.shape.volume for p in pieces)
    hits, free = collisions(pieces, boxes), loose(pieces, boxes)

    print(f"  parts                      {len(pieces)}")
    print(f"  weight with a parcel       {kg:.2f} kg, of which the parcel {parcel.weight:.2f} kg")
    print(f"  centre of mass             {centre[0]:+.1f}, {centre[1]:+.1f}, {centre[2]:+.1f} mm from where the simulator puts it")
    print(f"  resistance to turning      {inertia[0]:.3f}, {inertia[1]:.3f}, {inertia[2]:.3f} kg m2 (simulator {v.inertia_kgm2})")
    print(f"  rotor to the nearest part  {clear:.1f} mm")
    print(f"  arm bends at full thrust   {bend:.2f} mm")
    checks = {
        "inertia of a plain block matches the textbook": abs(own[0][0] / (6000 * (20 ** 2 + 30 ** 2) / 12) - 1) < 1e-6,
        "every shape is a valid solid": all(p.shape.is_valid and p.shape.volume > 0 for p in pieces),
        "same weight as in the simulator": abs(kg / v.mass_kg - 1) < 0.01,
        "room for a parcel of half a kilogram": parcel.weight >= 0.5,
        "balanced within 3 mm in every direction": max(map(abs, centre)) < 3,
        "same resistance to turning as in the simulator, within 5 %": all(abs(a / b - 1) < 0.05 for a, b in zip(inertia, v.inertia_kgm2)),
        "motors sit where the simulator thinks they are": all(dist((hubs[i].X, hubs[i].Y), (x * 1000, y * 1000)) < 0.5 for i, (x, y) in enumerate(motor_positions(v))),
        "propellers turn the way the simulator thinks": all((spin > 0) == (i % 2 == 0) for i, spin in enumerate(spins(v))),
        "no two parts share the same space": not hits,
        "nothing is loose": not free,
        "rotors stay 8 mm away from everything": clear >= 8,
        "stands on its skids, with the parcel 30 mm above the ground": abs(min(b.min.Z for b in boxes) - cad.GROUND) < 0.5 and parcel.shape.bounding_box().min.Z - cad.GROUND > 30,
        "arms bend less than 2 mm": bend < 2,
        "the STEP file opens again with the same volume": abs(again / volume - 1) < 1e-3,
    }
    print()
    for name, ok in checks.items():
        print("OK  " if ok else "FAIL", name)
    for text in hits[:12] + [f"loose: {n}" for n in free[:12]]:
        print("     ", text)
    return not all(checks.values())


if __name__ == "__main__":
    raise SystemExit(main())
