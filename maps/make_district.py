"""Draws the made-up island district and writes it as GeoJSON. The anchor is open sea, so nobody takes it for a real place.

Run: python maps/make_district.py && python -m sky_route_sim.mapbuild maps/district.geojson maps/district.json
"""
import json
import random
import sys
from math import cos, hypot, pi, sin
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from sky_route_sim.geo import LocalFrame  # noqa: E402
from sky_route_sim.geometry import distance, inside  # noqa: E402

R = random.Random(7)
LAT, LON = 36.5, 12.6
FRAME = LocalFrame(LAT, LON)
PITCH, STREET = 70.0, 22.0
PLACES = {"Harbor Pad": (-352, -262, "pad"), "Hilltop Clinic": (318, 298, "pad"), "Central Park": (-38, -168, "site"),
          "School Field": (-250, 178, "site"), "East Lawn": (308, -58, "site"), "North Green": (36, 330, "site")}
PARKS = {"Central Park": 74, "School Field": 44, "East Lawn": 50, "North Green": 44, "Harbor Pad": 34, "Hilltop Clinic": 36}
TOWERS = (30, 78)             # centre of the downtown towers
NO_FLY = [(150, 62), (222, 62), (222, 140), (150, 140)]


def lonlat(p):
    lat, lon = FRAME.to_geodetic(*p)
    return [round(lon, 9), round(lat, 9)]


def polygon(points, **props):
    ring = [lonlat(p) for p in points]
    return {"type": "Feature", "properties": props, "geometry": {"type": "Polygon", "coordinates": [ring + ring[:1]]}}


def line(points, **props):
    return {"type": "Feature", "properties": props, "geometry": {"type": "LineString", "coordinates": [lonlat(p) for p in points]}}


def point(p, **props):
    return {"type": "Feature", "properties": props, "geometry": {"type": "Point", "coordinates": lonlat(p)}}


def blob(x, y, r, wobble, n):
    phase = [R.uniform(0, 2 * pi) for _ in range(3)]
    out = []
    for i in range(n):
        a = 2 * pi * i / n
        d = r * (1 + wobble * sum(sin((k + 2) * a + phase[k]) / (k + 1) for k in range(3)) / 1.8)
        out.append((x + d * cos(a), y + d * sin(a)))
    return out


shore = blob(0, 0, 505, 0.05, 72)
lake = blob(-78, -196, 20, 0.12, 20)
features = [polygon(shore, kind="shore"), polygon(lake, kind="water"), polygon(NO_FLY, kind="no_fly", name="Hospital helipad")]
features += [point((x, y), kind=k, name=n) for n, (x, y, k) in PLACES.items()]
features += [polygon(blob(*PLACES[n][:2], r, 0.05, 28), kind="park") for n, r in PARKS.items()]

steps = [(-6.5 + i) * PITCH for i in range(14)]
for s in steps:
    for horizontal in (True, False):
        run = []
        for k in range(-100, 101):
            p = (k * 5.0, s) if horizontal else (s, k * 5.0)
            ok = inside(shore, *p) and distance(shore[:], *p) == 0 and min(hypot(p[0] - q[0], p[1] - q[1]) for q in shore) > 28 \
                and all(hypot(p[0] - PLACES[n][0], p[1] - PLACES[n][1]) > r for n, r in PARKS.items())
            if ok:
                run.append(p)
            if (not ok or k == 100) and run:
                if len(run) > 8:
                    features.append(line([run[0], run[-1]], kind="road"))
                run = []

for bx in steps[:-1]:
    for by in steps[:-1]:
        cx, cy = bx + PITCH / 2, by + PITCH / 2
        core = hypot(cx - TOWERS[0], cy - TOWERS[1])
        cells = [(cx, cy)] if core < 130 else [(cx + a * 12.5, cy + b * 12.5) for a in (-1, 1) for b in (-1, 1) if R.random() < 0.8]
        for x, y in cells:
            half = (R.uniform(14, 18), R.uniform(14, 18)) if core < 130 else (R.uniform(7, 10.5), R.uniform(7, 10.5))
            box = [(x - half[0], y - half[1]), (x + half[0], y - half[1]), (x + half[0], y + half[1]), (x - half[0], y + half[1])]
            if min(hypot(x - q[0], y - q[1]) for q in shore) < 48 or not inside(shore, x, y):
                continue
            if any(hypot(x - PLACES[n][0], y - PLACES[n][1]) < r + 14 for n, r in PARKS.items()):
                continue
            if distance(NO_FLY, x, y) == 0:
                height = 16.0
            elif core < 130:
                height = round(R.uniform(46, 92) * (1.12 - core / 420), 1)
            else:
                height = round(R.uniform(7, 27) * (1.1 - min(core, 450) / 900), 1)
            features.append(polygon(box, kind="building", height=height, height_reference="ground"))

for n, r in PARKS.items():
    x, y, _ = PLACES[n]
    for _ in range(int(r * 0.75)):
        a, d = R.uniform(0, 2 * pi), R.uniform(13, r - 4)
        p = (x + d * cos(a), y + d * sin(a))
        if distance(lake, *p) > 3:
            features.append(point(p, kind="tree"))

a, b = PLACES["Harbor Pad"][:2], PLACES["Hilltop Clinic"][:2]
out = {"type": "FeatureCollection", "name": "Made-up island district", "terrain": "flat", "anchor": {"lat": LAT, "lon": LON},
       "landmark": {"from": lonlat(a), "to": lonlat(b), "distance_m": round(hypot(b[0] - a[0], b[1] - a[1]), 1)},
       "features": features}
target = Path(__file__).with_name("district.geojson")
target.write_text(json.dumps(out, separators=(",", ":")).replace('{"type":"Feature"', '\n{"type":"Feature"') + "\n")
print(target.name, len(features), "features")
