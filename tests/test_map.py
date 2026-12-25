"""The map builder must refuse every map that could put the drone in the wrong place."""
import copy
import json

import pytest

from sky_route_sim import mapbuild
from sky_route_sim.config import ROOT, limits
from sky_route_sim.geo import LocalFrame
from sky_route_sim.mapbuild import MapError, build, load_bundle, save_bundle
from sky_route_sim.route import RouteGrid

LAT, LON = 36.5, 12.6
FRAME = LocalFrame(LAT, LON)


def ring(x, y, half=15):
    corners = [(x - half, y - half), (x + half, y - half), (x + half, y + half), (x - half, y + half), (x - half, y - half)]
    return [[FRAME.to_geodetic(*c)[1], FRAME.to_geodetic(*c)[0]] for c in corners]


def point(x, y, **props):
    lat, lon = FRAME.to_geodetic(x, y)
    return {"type": "Feature", "properties": props, "geometry": {"type": "Point", "coordinates": [lon, lat]}}


def area(x, y, half=15, **props):
    return {"type": "Feature", "properties": props, "geometry": {"type": "Polygon", "coordinates": [ring(x, y, half)]}}


@pytest.fixture
def raw():
    a, b = FRAME.to_geodetic(-200, 0), FRAME.to_geodetic(200, 0)
    return {
        "type": "FeatureCollection", "name": "test", "terrain": "flat",
        "anchor": {"lat": LAT, "lon": LON},
        "landmark": {"from": [a[1], a[0]], "to": [b[1], b[0]], "distance_m": 400.0},
        "features": [
            point(-200, 0, kind="pad", name="Harbor Pad"),
            point(200, 0, kind="pad", name="Hilltop Clinic"),
            area(0, 0, 20, kind="building", height=70, height_reference="ground"),
            area(0, 200, 20, kind="building", height=12, height_reference="ground"),
        ]}


def test_builds_local_metres(raw):
    m = build(raw)
    assert m["places"]["Harbor Pad"]["x"] == pytest.approx(-200, abs=0.01)
    assert m["buildings"][0]["height"] == 70


def test_missing_height_is_assumed_and_marked(raw):
    del raw["features"][2]["properties"]["height"]
    b = build(raw)["buildings"][0]
    assert (b["height"], b["height_source"]) == (limits().assumed_building_m, "assumed")


def test_openstreetmap_tags_are_understood(raw):
    raw["features"][2]["properties"] = {"building": "yes", "building:levels": "10"}
    b = build(raw)["buildings"][0]
    assert (b["height"], b["height_source"]) == (30, "levels")


def swap_axes(node):
    if isinstance(node, list) and len(node) == 2 and all(isinstance(n, float) for n in node):
        node.reverse()
    elif isinstance(node, list):
        [swap_axes(n) for n in node]
    elif isinstance(node, dict):
        [swap_axes(n) for n in node.values()]


def corrupt(raw, how):
    f = raw["features"]
    if how == "swapped coordinates":
        swap_axes(f)
    elif how == "another coordinate system":
        raw["crs"] = {"type": "name", "properties": {"name": "urn:ogc:def:crs:EPSG::3857"}}
    elif how == "no anchor":
        del raw["anchor"]
    elif how == "far from the anchor":
        raw["anchor"]["lat"] += 0.1
    elif how == "height above the sea":
        f[2]["properties"]["height_reference"] = "sea"
    elif how == "height without reference":
        del f[2]["properties"]["height_reference"]
    elif how == "negative height":
        f[2]["properties"]["height"] = -3
    elif how == "terrain not declared":
        del raw["terrain"]
    elif how == "stretched distances":
        raw["landmark"]["distance_m"] = 497.0
    elif how == "no landmark":
        del raw["landmark"]
    elif how == "open outline":
        f[2]["geometry"]["coordinates"][0].pop()
    elif how == "not a number":
        f[0]["geometry"]["coordinates"][0] = float("nan")
    elif how == "two places with one name":
        f[1]["properties"]["name"] = "harbor pad"
    elif how == "latitude above 90":
        f[0]["geometry"]["coordinates"][1] = 96.5
    return raw


@pytest.mark.parametrize("how", [
    "swapped coordinates", "another coordinate system", "no anchor", "far from the anchor", "height above the sea",
    "height without reference", "negative height", "terrain not declared", "stretched distances", "no landmark",
    "open outline", "not a number", "two places with one name", "latitude above 90"])
def test_a_corrupted_map_is_refused(raw, how):
    build(copy.deepcopy(raw))          # the clean one is fine, so the damage is what gets refused
    with pytest.raises(MapError):
        build(corrupt(raw, how))


def test_bundle_round_trip_and_tampering(raw, tmp_path):
    path = tmp_path / "m.json"
    save_bundle(build(raw), path)
    assert load_bundle(path).places["Harbor Pad"]["x"] == pytest.approx(-200, abs=0.01)
    text = path.read_text()
    assert '"height": 70' in text
    path.write_text(text.replace('"height": 70', '"height": 10'))
    with pytest.raises(MapError, match="changed"):
        load_bundle(path)


def test_missing_bundle_is_an_error_not_a_substitute(tmp_path):
    with pytest.raises(MapError, match="not found"):
        load_bundle(tmp_path / "nothing.json")


def test_route_goes_around_the_tower_but_over_the_low_building(raw, tmp_path):
    save_bundle(build(raw), tmp_path / "m.json")
    m, lim = load_bundle(tmp_path / "m.json"), limits()
    path = RouteGrid(m, lim).path((-200, 0), (200, 0))
    assert path[0] == (-200, 0) and path[-1] == (200, 0) and len(path) > 2
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        for k in range(101):
            x, y = x0 + (x1 - x0) * k / 100, y0 + (y1 - y0) * k / 100
            assert m.distance_to_walls(x, y, lim.altitude_m) >= lim.route_clearance_m
    assert len(RouteGrid(m, lim).path((-60, 200), (60, 200))) == 2


def test_no_route_out_of_a_closed_area(raw):
    m = mapbuild.DistrictMap(build(raw))
    assert RouteGrid(m, limits()).path((-200, 0), (0, 0)) is None


def test_the_shipped_district_is_up_to_date():
    raw = json.loads((ROOT / "maps/district.geojson").read_text())
    assert build(raw) == {k: v for k, v in json.loads((ROOT / "maps/district.json").read_text()).items() if k != "sha256"}
