"""Writes the files other programs open.

    cad/octocopter.step   the whole drone, for SolidWorks, FreeCAD, Fusion and others
    cad/parts/            the printed parts, STEP to change them and STL to print them
    cad/parts.csv         what it is made of
    cad/meshes.npz        surfaces for the Blender replay

Run: cad/.venv/bin/python cad/export.py
"""
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np
from build123d import Color, Compound, Pos, Rot, export_step, export_stl

import octocopter as cad

HERE = Path(__file__).resolve().parent


def write_step(pieces):
    for p in pieces:
        p.shape.label, p.shape.color = p.name, Color(*cad.COLOURS[p.material])
    export_step(Compound(label="Octocopter", children=[p.shape for p in pieces]), str(HERE / "octocopter.step"))


def write_parts():
    folder = HERE / "parts"
    folder.mkdir(exist_ok=True)
    flat = {"arm-clamp": Pos(-cad.CLAMP_AT[0], 0, -cad.ARM_Z) * cad.clamp(cad.CLAMP_AT[0]),
            "motor-mount": Rot(180, 0, 0) * Pos(-cad.ARM, 0, -cad.MOUNT_TOP) * cad.motor_mount()}
    for name, shape in flat.items():
        shape.label = name
        export_step(shape, str(folder / f"{name}.step"))
        export_stl(shape, str(folder / f"{name}.stl"), tolerance=0.05, angular_tolerance=0.2)


def write_list(pieces):
    rows = defaultdict(list)
    for p in pieces:
        rows[p.name, p.material, "bought, weight assumed" if p.kg else "made"].append(p.weight)
    with open(HERE / "parts.csv", "w", newline="") as file:
        table = csv.writer(file, lineterminator="\n")
        table.writerow(["Part", "Count", "Material", "Origin", "Grams each", "Grams together"])
        for (name, material, origin), w in sorted(rows.items(), key=lambda r: -sum(r[1])):
            table.writerow([name, len(w), material, origin, round(w[0] * 1000), round(sum(w) * 1000)])
        table.writerow(["All parts", len(pieces), "", "", "", round(sum(p.weight for p in pieces) * 1000)])


def write_meshes(pieces):
    data = {}
    for i, p in enumerate(pieces):
        points, triangles = p.shape.tessellate(0.35, 0.35)
        data[f"{i}/points"] = np.array([tuple(q) for q in points], "f4") / 1000       # metres, like the simulator
        data[f"{i}/triangles"] = np.array(triangles, "i4")
        data[f"{i}/about"] = np.array([p.name, p.material, str(p.spins)])
    np.savez_compressed(HERE / "meshes.npz", **data)
    return sum(len(v) for k, v in data.items() if k.endswith("triangles"))


if __name__ == "__main__":
    everything = cad.build()
    write_parts()
    write_list(everything)
    print(write_meshes(everything), "triangles")
    write_step(everything)
