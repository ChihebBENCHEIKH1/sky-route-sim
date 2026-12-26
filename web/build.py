"""Puts the website together in web/dist: the page, the simulator's own Python files, the CAD drone and the video.

    python web/build.py && python -m http.server -d web/dist 8123
"""
import json
import shutil
import zipfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "dist"
PAGE = ("index.html", "style.css", "app.js", "scene.js", "worker.js", "poster.jpg")
SIMULATOR = ("src/**/*.py", "config/*.json", "schema/*.json", "maps/district.json")
SPAN = 0.8                    # metres that a 16-bit number covers on each side, a little more than the drone
BLADE_GRID_M = 0.004          # propellers are simplified to this: their CAD mesh is finer than a screen


def simulator():
    with zipfile.ZipFile(OUT / "simulator.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for pattern in SIMULATOR:
            for f in sorted(ROOT.glob(pattern)):
                z.write(f, f.relative_to(ROOT))


def simplify(points, triangles, grid):
    """Merges points that fall in the same cell of a grid, and drops triangles that disappear."""
    _, first, where = np.unique(np.round(points / grid).astype(int), axis=0, return_index=True, return_inverse=True)
    triangles = where.ravel()[triangles]
    a, b, c = triangles.T
    return points[first], triangles[(a != b) & (b != c) & (c != a)]


def drone():
    """All parts by material. The propellers stay apart, each around its own axis."""
    car = json.loads((ROOT / "config/octocopter.json").read_text())
    groups, blob = {}, b""
    with np.load(ROOT / "cad/meshes.npz") as f:
        for k in range(len(f.files) // 3):
            _, kind, spins = map(str, f[f"{k}/about"])
            points, triangles = f[f"{k}/points"].astype(float), f[f"{k}/triangles"]
            if spins != "-1":
                a = 2 * np.pi / car["motors"] * (int(spins) + 0.5)
                points = points - [car["arm_m"] * np.cos(a), car["arm_m"] * np.sin(a), car["rotor_height_m"]]
                points, triangles = simplify(points, triangles, BLADE_GRID_M)
            groups.setdefault((kind, int(spins)), []).append((points, triangles))
    parts = []
    for (kind, spins), meshes in sorted(groups.items()):
        corners = np.concatenate([p[t].reshape(-1, 3) for p, t in meshes])      # three corners for each triangle: the page works out the edges
        numbers = np.round(corners / SPAN * 32767).astype("<i2")
        parts.append({"material": kind, "rotor": spins, "from": len(blob), "count": numbers.size})
        blob += numbers.tobytes()
    (OUT / "drone.bin").write_bytes(blob)
    (OUT / "drone.json").write_text(json.dumps({"span": SPAN, "vehicle": car, "parts": parts}))


def main():
    shutil.rmtree(OUT, ignore_errors=True)
    OUT.mkdir()
    for name in PAGE:
        shutil.copy(HERE / name, OUT)
    shutil.copy(ROOT / "maps/district.json", OUT)
    shutil.copy(ROOT / "renders/sky-route-sim.mp4", OUT)
    simulator()
    drone()
    for f in sorted(OUT.iterdir()):
        print(f"{f.stat().st_size / 1000:9.0f} kB  {f.name}")


if __name__ == "__main__":
    main()
