"""The safety core on two very different vehicles: one that flies and one that drives."""
import ast
import dataclasses
from math import cos, hypot, sin

import pytest

from rig import LIM, MAP, Rig, disc, landed
from sky_route_sim.config import ROOT
from sky_route_sim.core import MissionRefused, safe_speed, stop_distance
from sky_route_sim.intent import Health, Kind, Order
from sky_route_sim.mission import Step

both = pytest.mark.parametrize("flies", [True, False], ids=["flying", "driving"])


def cruising(flies=True, seconds=30, **kw):
    r = Rig(flies, **kw).run(seconds)
    assert r.state == "CRUISE"
    return r


def ahead(r, metres, size=4):
    """An obstacle in the direction of travel. Its near side is [metres] away."""
    v = hypot(r.car.vx, r.car.vy)
    return disc(r.car.x + r.car.vx / v * (metres + size), r.car.y + r.car.vy / v * (metres + size), size, -1, 60)


@both
def test_arrives_and_stops(flies):
    r = Rig(flies).run(400, landed)
    assert landed(r) and r.at("Hilltop Clinic")
    assert r.states == ["TAKEOFF", "CRUISE", "LANDING", "LANDED"]


@both
def test_there_and_back(flies):
    r = Rig(flies, "go to Central Park then return home").run(500, landed)
    assert landed(r) and r.at("Harbor Pad")


@both
def test_never_faster_than_the_limit(flies):
    assert cruising(flies).run(60).top_speed <= LIM.cruise_ms * 1.02


@both
def test_heartbeat_loss_holds_then_goes_home(flies):
    r = cruising(flies)
    r.beats = False
    r.run(LIM.heartbeat_timeout_s - 0.3)
    assert r.state == "CRUISE"
    r.run(0.6)
    assert r.state == "HOLD"
    r.run(4)
    assert hypot(r.car.vx, r.car.vy) < 0.2
    r.run(400, landed)
    assert r.states[-3:] == ["HOLD", "RTL", "LANDED"] and r.at("Harbor Pad")


def test_heartbeat_back_in_time_resumes_but_not_after_going_home():
    r = cruising()
    r.beats = False
    r.run(3)
    r.beats = True
    assert r.run(1).state == "CRUISE"
    r.beats = False
    r.run(8)
    r.beats = True
    assert r.run(5).state == "RTL"


def test_heartbeat_of_another_mission_does_not_count():
    r = cruising()
    r.beat_id = "someone else"
    assert r.run(1.5).state == "HOLD"


@both
def test_silent_obstacle_sensor(flies):
    r = cruising(flies)
    r.scans = False
    assert r.run(0.5).state == "HOLD"
    r.run(LIM.scan_hold_s + 0.2)
    assert r.state == "DIVERT"
    r.top_speed = 0
    r.run(400, landed)
    assert landed(r) and r.top_speed <= LIM.blind_ms * 1.05


def test_lost_position_sinks_level():
    r = cruising()
    r.poses = False
    r.run(LIM.position_timeout_s + 0.1)
    assert r.state == "LAND_NOW" and r.intent.kind is Kind.LEVEL_DESCENT and r.intent.vz < 0


@both
@pytest.mark.parametrize("usable", [12.0, 9.0])
def test_fog_limits_the_speed(flies, usable):
    r = cruising(flies)
    r.usable = usable
    r.run(6)
    r.top_speed = 0
    r.run(15)
    limit = safe_speed(usable, r.car.capabilities.braking, LIM)
    assert r.state == "SLOW" and 0.8 * limit < r.top_speed <= limit * 1.02


def test_safe_speed_is_the_speed_that_stops_in_time():
    for usable in (5, 8, 12, 14):
        v = safe_speed(usable, 3.57, LIM)
        assert stop_distance(v, 3.57, LIM) + LIM.clearance_m == pytest.approx(usable)
    assert safe_speed(2.9, 3.57, LIM) == 0


def test_too_little_sight_holds_then_goes_home():
    r = cruising()
    r.usable = LIM.min_range_m - 0.5
    assert r.run(0.3).state == "HOLD"
    assert r.run(LIM.fog_hold_s + 0.2).state == "RTL"


@both
@pytest.mark.parametrize("metres", [30, 20])
def test_goes_around_a_surprise_obstacle(flies, metres):
    r = cruising(flies)
    r.obstacles = [ahead(r, metres)]
    r.run(400, landed)
    assert "AVOID" in r.states and landed(r) and r.at("Hilltop Clinic")
    assert r.closest >= LIM.clearance_m


def test_an_obstacle_too_close_asks_for_the_emergency_brake():
    r = cruising()
    r.obstacles = [ahead(r, 9)]
    r.run(0.3)
    assert r.intent.emergency and hypot(r.intent.vx, r.intent.vy) < 0.1


def test_enclosed_touches_nothing_and_gives_up():
    r = cruising()
    r.obstacles = [disc(r.car.x + 13 * cos(a / 10), r.car.y + 13 * sin(a / 10), 1.5, -1, 60) for a in range(63)]
    r.run(LIM.blocked_hold_s + 15)
    assert r.state == "RTL" and r.closest > 1


@pytest.mark.parametrize("health,state", [(Health.WEAK, "RTL"), (Health.LOST, "DIVERT"), (Health.UNCONTROLLABLE, "TERMINATE")])
def test_motor_faults(health, state):
    r = cruising()
    r.health = health
    assert r.run(0.1).state == state


def test_divert_lands_at_a_mapped_place():
    r = cruising()
    r.health = Health.LOST
    r.run(200, landed)
    assert any(r.at(n) for n in MAP.places)


def test_emergency_stop_lands_and_terminate_cuts():
    r = cruising()
    r.order = Order.LAND
    r.run(0.1)
    assert r.state == "LAND_NOW" and r.intent.kind is Kind.MOVE
    r.order = Order.TERMINATE
    r.run(0.1)
    assert r.state == "TERMINATE" and r.intent.kind is Kind.CUT


def test_low_battery_goes_home_and_empty_battery_lands():
    r = cruising()
    r.battery = LIM.battery_rtl - 0.01
    assert r.run(0.1).state == "RTL"
    r.battery = LIM.battery_land - 0.01
    assert r.run(0.1).state == "LAND_NOW"


def test_heading_out_of_the_fence_turns_back():
    r = cruising()
    r.car.x, r.car.y, r.car.vx, r.car.vy = 474.0, 0.0, 8.0, 0.0
    assert r.run(0.1).state == "RTL"


@pytest.mark.parametrize("step", [Step(LIM.waypoint_m + 1, 0, "x"), Step(float("nan"), 0, "x"), Step(0, -5000, "x")])
def test_the_core_checks_the_mission_again(step):
    r = Rig()
    with pytest.raises(MissionRefused):
        r.core.offer(dataclasses.replace(r.mission, steps=(step,)))


def test_a_new_mission_is_refused_in_the_air():
    r = cruising()
    with pytest.raises(MissionRefused, match="air"):
        r.core.offer(r.mission)


def test_nothing_moves_without_a_mission():
    r = Rig()
    r.core.withdraw()
    r.run(3)
    assert r.state == "PREFLIGHT" and r.intent.kind is Kind.STILL


def imports(name):
    tree = ast.parse((ROOT / "src/sky_route_sim" / name).read_text())
    return {n.module or "" for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)} | {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}


def test_layers_stay_apart():
    """Planning cannot reach a vehicle, and the core cannot reach the truth."""
    vehicles = ("adapters", "allocation", "physics", "faults", "sensors", "simulation")
    for module in ("mission.py", "mapbuild.py", "route.py", "core.py", "states.py"):
        assert not [i for i in imports(module) if any(v in i for v in vehicles)], module
    assert not [i for i in imports("mission.py") if "core" in i or "intent" in i]
