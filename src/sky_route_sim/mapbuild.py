"""Turns a GeoJSON file into a checked map bundle in local metres. A doubtful map is refused, never repaired.

Run: python -m sky_route_sim.mapbuild maps/district.geojson maps/district.json
"""
import hashlib
import json
import sys
from math import hypot, isfinite
from pathlib import Path

from .config import limits
from .geo import LocalFrame
from .geometry import bounds, distance, inside

WGS84_NAMES = ("CRS84", "EPSG::4326", "EPSG:4326")
SCENERY = ("road", "park", "water", "shore", "tree")
LANDMARK_ERROR = 0.005        # share of the declared distance
LEVEL_M = 3.0


class MapError(ValueError):
    pass


def _need(ok, message):
    if not ok:
        raise MapError(message)


def _height(props, name, lim):
    """(metres above ground, where the number comes from)"""
    text, levels = props.get("height"), props.get("building:levels")
    if text is None and levels is None:
        return lim.assumed_building_m, "assumed"
    try:
        value = float(text) if text is not None else float(levels) * LEVEL_M
    except (TypeError, ValueError):
        raise MapError(f"{name}: height is not a number") from None
    _need(isfinite(value) and 0 < value < 1000, f"{name}: impossible height {value}")
    if "building" in props:       # OpenStreetMap defines building heights as above ground
        return value, "height" if text is not None else "levels"
    _need(props.get("height_reference") == "ground",
          f"{name}: height must be above ground, got reference {props.get('height_reference')!r}")
    return value, "height"


def build(raw):
    lim = limits()
    _need(raw.get("type") == "FeatureCollection", "not a GeoJSON FeatureCollection")
    crs = raw.get("crs")
    if crs is not None:
        name = str(crs.get("properties", {}).get("name", "")) if isinstance(crs, dict) else ""
        _need(any(n in name for n in WGS84_NAMES), f"coordinates must be WGS84 longitude and latitude, got {name or crs}")
    _need(raw.get("terrain") == "flat", "terrain must be declared: only \"flat\" is supported")
    anchor = raw.get("anchor") or {}
    _need({"lat", "lon"} <= anchor.keys(), "the map needs an anchor with lat and lon")
    frame = LocalFrame(anchor["lat"], anchor["lon"])

    def local(c, name):
        _need(isinstance(c, list) and len(c) >= 2 and all(isinstance(n, (int, float)) and isfinite(n) for n in c[:2]),
              f"{name}: a coordinate is not a number")
        lon, lat = c[:2]
        _need(abs(lat) <= 90 and abs(lon) <= 180, f"{name}: {lat}, {lon} is not on Earth")
        x, y = frame.to_local(lat, lon)
        _need(hypot(x, y) <= lim.map_radius_m, f"{name}: more than {lim.map_radius_m:.0f} m from the anchor. Are latitude and longitude swapped?")
        return [round(x, 2), round(y, 2)]

    def outline(geometry, name):
        _need(geometry.get("type") == "Polygon", f"{name}: expected a polygon")
        ring = geometry["coordinates"][0]
        _need(len(ring) >= 4 and ring[0] == ring[-1], f"{name}: the outline is not closed")
        return [local(c, name) for c in ring[:-1]]

    mark = raw.get("landmark")
    _need(isinstance(mark, dict) and {"from", "to", "distance_m"} <= mark.keys(), "the map needs one landmark distance to check its scale")
    (ax, ay), (bx, by) = local(mark["from"], "landmark"), local(mark["to"], "landmark")
    measured = hypot(bx - ax, by - ay)
    _need(mark["distance_m"] > 0 and abs(measured / mark["distance_m"] - 1) <= LANDMARK_ERROR,
          f"scale is wrong: the landmark is {measured:.1f} m long here, declared as {mark['distance_m']}")

    out = {"schema": 1, "name": raw.get("name", ""), "anchor": {"lat": anchor["lat"], "lon": anchor["lon"]},
           "axes": "x east, y north, z metres above ground", "buildings": [], "no_fly": [], "places": {},
           "scenery": {k: [] for k in SCENERY}}
    names = set()
    for i, f in enumerate(raw.get("features", [])):
        props, geometry = f.get("properties") or {}, f.get("geometry") or {}
        kind = props.get("kind") or ("building" if "building" in props else "")
        name = str(props.get("name") or f"{kind or 'feature'} {i}")
        if kind == "building":
            height, source = _height(props, name, lim)
            out["buildings"].append({"id": i, "polygon": outline(geometry, name), "height": height, "height_source": source})
        elif kind == "no_fly":
            out["no_fly"].append({"name": name, "polygon": outline(geometry, name)})
        elif kind in ("pad", "site"):
            _need(geometry.get("type") == "Point" and props.get("name"), f"{name}: a place needs a name and a point")
            _need(name.casefold() not in names, f"two places are called {name}")
            names.add(name.casefold())
            x, y = local(geometry["coordinates"], name)
            out["places"][name] = {"x": x, "y": y, "kind": kind}
        elif kind in SCENERY:
            c = geometry["coordinates"]
            shape = {"Polygon": lambda: outline(geometry, name), "LineString": lambda: [local(p, name) for p in c],
                     "Point": lambda: local(c, name)}.get(geometry.get("type"))
            _need(shape, f"{name}: unknown shape {geometry.get('type')}")
            out["scenery"][kind].append(shape())
    _need(out["places"], "the map has no named place to fly to")
    return out


def _digest(bundle):
    body = {k: v for k, v in bundle.items() if k != "sha256"}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def save_bundle(bundle, path):
    Path(path).write_text(json.dumps({**bundle, "sha256": _digest(bundle)}, indent=0) + "\n")


def load_bundle(path):
    path = Path(path)
    if not path.exists():
        raise MapError(f"map not found: {path}")
    try:
        bundle = json.loads(path.read_text())
    except json.JSONDecodeError as e:
        raise MapError(f"map is not readable: {e}") from None
    _need(bundle.get("sha256") == _digest(bundle), f"{path.name} was changed after it was built. Build it again")
    return DistrictMap(bundle)


class DistrictMap:
    """The checked map, with the questions a flight needs answered."""

    def __init__(self, bundle):
        self.bundle = bundle
        self.sha256 = bundle.get("sha256") or _digest(bundle)
        self.frame = LocalFrame(bundle["anchor"]["lat"], bundle["anchor"]["lon"])
        self.buildings, self.no_fly, self.places = bundle["buildings"], bundle["no_fly"], bundle["places"]
        self.shore, self.water = bundle["scenery"]["shore"], bundle["scenery"]["water"]
        self._over = limits().vertical_clearance_m
        self._boxes = [(*bounds(b["polygon"]), b) for b in self.buildings]

    def walls(self, z):
        """Outlines that may not be crossed at height z: buildings too tall to fly over, and no-fly areas."""
        return [b["polygon"] for b in self.buildings if b["height"] > z - self._over] + [n["polygon"] for n in self.no_fly]

    def distance_to_walls(self, x, y, z):
        return min((distance(p, x, y) for p in self.walls(z)), default=float("inf"))

    def buildings_near(self, x, y, reach):
        return [b for x0, y0, x1, y1, b in self._boxes if x0 - reach <= x <= x1 + reach and y0 - reach <= y <= y1 + reach]

    def roof_under(self, x, y):
        """Height of the building at this point, 0 on open ground."""
        return max((b["height"] for b in self.buildings_near(x, y, 0) if inside(b["polygon"], x, y)), default=0.0)

    def why_not_land(self, x, y, clear):
        """A reason, or None when the spot is open ground."""
        if any(inside(n["polygon"], x, y) for n in self.no_fly):
            return "inside a no-fly area"
        if self.shore and not any(inside(s, x, y) for s in self.shore) or any(inside(w, x, y) for w in self.water):
            return "on water"
        if any(distance(b["polygon"], x, y) < clear for b in self.buildings_near(x, y, clear)):
            return "on or beside a building"
        return None


if __name__ == "__main__":
    source, target = sys.argv[1:3]
    result = build(json.loads(Path(source).read_text()))
    save_bundle(result, target)
    assumed = sum(b["height_source"] == "assumed" for b in result["buildings"])
    print(f"{target}: {len(result['buildings'])} buildings ({assumed} with an assumed height), {len(result['places'])} places")
