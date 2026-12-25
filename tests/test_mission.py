"""Nothing reaches the safety layer unless it is well formed, on the map, and was really asked for."""
import json

import pytest

from sky_route_sim.config import ROOT, limits
from sky_route_sim.mapbuild import load_bundle
from sky_route_sim.mission import MissionRejected, emergency_word, parse, validate

MAP, LIM = load_bundle(ROOT / "maps/district.json"), limits()
HOME = "Harbor Pad"


def plan(*steps, outcome="plan", reason=""):
    return json.dumps({"outcome": outcome, "reason": reason, "steps": list(steps)})


def go(**target):
    return {"action": "goto", **target}


def run(command):
    return validate(parse(command, MAP), command, MAP, LIM)


def test_place_names():
    m = run("fly from Harbor Pad to Hilltop Clinic, avoid obstacles")
    clinic = MAP.places["Hilltop Clinic"]
    assert [(s.x, s.y) for s in m.steps] == [(clinic["x"], clinic["y"])]


def test_there_and_back():
    m = run("go to the hilltop clinic, avoid obstacles, then return home")
    home = MAP.places[HOME]
    assert len(m.steps) == 2 and (m.steps[1].x, m.steps[1].y) == (home["x"], home["y"])


def test_local_metres_and_degrees_reach_the_same_point():
    p = MAP.places["Central Park"]
    lat, lon = MAP.frame.to_geodetic(p["x"], p["y"])
    a = run(f"go to ({p['x']}, {p['y']})").steps[0]
    b = run(f"go to lat {lat:.7f} lon {lon:.7f}").steps[0]
    assert (a.x, a.y) == pytest.approx((b.x, b.y), abs=0.05)


@pytest.mark.parametrize("command", ["go to the kitchen", "", "go to Hilltop Clinic then the kitchen", "do a barrel roll"])
def test_unclear_commands_make_no_plan(command):
    with pytest.raises(MissionRejected, match="cannot plan"):
        run(command)


@pytest.mark.parametrize("command", ["STOP", "stop now!", "emergency stop", "land now"])
def test_stop_words_are_recognised_without_the_parser(command):
    assert emergency_word(command)


def test_a_normal_command_is_not_an_emergency():
    assert not emergency_word("go to Hilltop Clinic, stop at Central Park")


ASKED = "go to (-38, -168)"


@pytest.mark.parametrize("name,text", [
    ("not json", "fly there"),
    ("NaN", '{"outcome":"plan","reason":"","steps":[{"action":"goto","east":NaN,"north":-168}]}'),
    ("infinity by overflow", '{"outcome":"plan","reason":"","steps":[{"action":"goto","east":1e999,"north":-168}]}'),
    ("same key twice", '{"outcome":"plan","reason":"","reason":"x","steps":[{"action":"return_home"}]}'),
    ("unknown action", plan({"action": "land_on_roof"})),
    ("extra field", plan({"action": "return_home", "speed": 50})),
    ("half a point", plan({"action": "goto", "east": -38})),
    ("two kinds of target", plan(go(east=-38, north=-168, place="Harbor Pad"))),
    ("text as number", plan(go(east="-38", north=-168))),
    ("no steps", plan()),
    ("too many steps", plan(*[{"action": "return_home"}] * 11)),
    ("refusal with steps", plan({"action": "return_home"}, outcome="cannot_plan")),
    ("huge answer", plan({"action": "return_home"}, reason="x" * 20000)),
])
def test_malformed_answers_are_rejected(name, text):
    with pytest.raises(MissionRejected):
        validate(text, ASKED + " then return home", MAP, LIM)


def test_invented_point_inside_the_map_is_rejected():
    validate(plan(go(east=-38, north=-168)), ASKED, MAP, LIM)
    with pytest.raises(MissionRejected, match="never mentioned"):
        validate(plan(go(east=-38, north=-160)), ASKED, MAP, LIM)


def test_swapped_numbers_are_rejected():
    with pytest.raises(MissionRejected, match="never mentioned"):
        validate(plan(go(east=-168, north=-38)), ASKED, MAP, LIM)


def test_a_real_place_nobody_asked_for_is_rejected():
    with pytest.raises(MissionRejected, match="never mentioned"):
        validate(plan(go(place="Hilltop Clinic")), "go to Central Park", MAP, LIM)


def test_unasked_return_is_rejected():
    with pytest.raises(MissionRejected, match="never mentioned"):
        validate(plan(go(east=-38, north=-168), {"action": "return_home"}), ASKED, MAP, LIM)


def test_limits_are_exact_and_nothing_is_trimmed():
    inside = LIM.waypoint_m
    for value in (inside + 0.01, 4000):
        with pytest.raises(MissionRejected, match="outside"):
            validate(plan(go(east=value, north=0)), f"go to ({value}, 0)", MAP, LIM)


def test_one_bad_step_rejects_the_whole_mission():
    with pytest.raises(MissionRejected):
        validate(plan(go(east=-38, north=-168), go(east=900, north=0)), "go to (-38, -168) then (900, 0)", MAP, LIM)


def test_cannot_land_on_a_roof_or_in_a_no_fly_area():
    b = max(MAP.buildings, key=lambda b: b["height"])
    x = round(sum(p[0] for p in b["polygon"]) / len(b["polygon"]))
    y = round(sum(p[1] for p in b["polygon"]) / len(b["polygon"]))
    with pytest.raises(MissionRejected, match="cannot land"):
        run(f"go to ({x}, {y})")
    z = MAP.no_fly[0]["polygon"]
    x, y = round(sum(p[0] for p in z) / len(z)), round(sum(p[1] for p in z) / len(z))
    with pytest.raises(MissionRejected, match="no-fly"):
        run(f"go to ({x}, {y})")
