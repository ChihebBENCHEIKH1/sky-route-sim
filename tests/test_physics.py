"""The physics against results worked out by hand, and the motor allocation against the design table."""
import json
from math import atan, degrees, hypot, radians, sqrt, tanh

import pytest

from sky_route_sim.adapters.octocopter import Allocator, Octocopter
from sky_route_sim.allocation import effect_rows
from sky_route_sim.config import AIR, G, ROOT, vehicle
from sky_route_sim.intent import TICKS, Health, Kind, MotionIntent
from sky_route_sim.physics import Body
from sky_route_sim.quat import from_yaw, rotate, tilt_of

V = vehicle()
DT = 1 / TICKS
W = V.mass_kg * G
FULL = [1.0] * V.motors


def rpm_for(thrust):
    return V.max_rpm * sqrt(thrust / (V.thrust_to_weight * W / V.motors))


def fly(body, seconds, rpm, health=FULL, wind=(0, 0, 0), floor=-1e9):
    for _ in range(round(seconds * TICKS)):
        body.step(DT, rpm, health, wind, floor)
    return body


def test_free_fall_without_air():
    b = Body(V, drag=0)
    b.p = [0, 0, 100.0]
    fly(b, 2, [0] * 8)
    assert b.v[2] == pytest.approx(-2 * G, rel=1e-6)
    assert b.p[2] == pytest.approx(100 - 2 * G, abs=0.03)


def test_free_fall_with_air_follows_the_textbook_curve():
    b = Body(V)
    b.p = [0, 0, 500.0]
    fly(b, 3, [0] * 8)
    end = sqrt(2 * W / (AIR * V.drag_area_m2))
    assert -b.v[2] == pytest.approx(end * tanh(G * 3 / end), rel=0.002)


def test_hover_thrust_holds_the_weight():
    b = Body(V)
    b.p, r = [0, 0, 10.0], rpm_for(W / 8)
    b.rpm = [r] * 8
    fly(b, 5, [r] * 8)
    assert b.p[2] == pytest.approx(10, abs=1e-6) and hypot(*b.w) < 1e-9


def test_motors_reach_63_percent_after_one_lag():
    b = Body(V)
    fly(b, V.motor_lag_s, [1000] * 8)
    assert b.rpm[0] == pytest.approx(632, abs=5)


@pytest.mark.parametrize("axis,motors,sign", [(0, (0, 1, 2, 3), 1), (0, (4, 5, 6, 7), -1), (1, (0, 1, 6, 7), -1), (2, (0, 2, 4, 6), 1)])
def test_turning_directions(axis, motors, sign):
    """More thrust on the left rolls right, more in front lifts the nose, and yaw follows the spin."""
    b, hover = Body(V), rpm_for(W / 8)
    b.p = [0, 0, 50.0]
    rpm = [hover * (1.05 if i in motors else 1) for i in range(8)]
    fly(b, 0.1, rpm)
    assert b.w[axis] * sign > 0.001 and all(abs(b.w[k]) < 1e-6 for k in range(3) if k != axis)


def test_wind_pushes_downwind_at_the_right_strength():
    b, r = Body(V), rpm_for(W / 8)
    b.p, b.rpm = [0, 0, 50.0], [r] * 8
    b.step(DT, [r] * 8, FULL, (10.0, 0, 0), -1e9)
    assert b.v[0] / DT == pytest.approx(0.5 * AIR * V.drag_area_m2 * 100 / V.mass_kg, rel=1e-3)
    assert b.v[1] == 0


def test_parachute_reaches_its_design_speed():
    b = Body(V)
    b.p = [0, 0, 200.0]
    b.release_parachute()
    fly(b, 12, [0] * 8)
    assert -b.v[2] == pytest.approx(V.parachute_descent_ms, rel=0.03)


def test_dead_motor_gives_nothing():
    b = Body(V)
    fly(b, 1, [8000] * 8, health=[0.0] + [1.0] * 7)
    assert b.rpm[0] < 1 and b.rpm[1] > 7900


def test_touchdown_speed_is_recorded_and_the_drone_stays_put():
    b = Body(V)
    b.p, b.v = [0, 0, 2.0], [0, 0, -1.0]
    fly(b, 2, [0] * 8, floor=0)
    assert b.contact and b.touchdown == pytest.approx(sqrt(1 + 2 * G * (2 - V.gear_height_m)), rel=0.01)
    assert b.v == [0, 0, 0] and b.p[2] == pytest.approx(V.gear_height_m)


def test_a_small_second_bounce_does_not_hide_a_hard_landing():
    b = Body(V)
    b.p, b.v = [0, 0, 1.0], [0, 0, -3.0]
    fly(b, 1, [0] * 8, floor=0)
    hard = b.touchdown
    b.v, b.contact = [0, 0, 0.05], False
    fly(b, 1, [0] * 8, floor=0)
    assert hard > 3 and b.touchdown == hard


def wrench(f):
    return [sum(a * b for a, b in zip(row, f)) for row in effect_rows(V)]


def test_allocation_makes_exactly_what_was_asked():
    want = (W, 0.8, -0.5, 0.1)
    f, ok = Allocator(V).solve(want, FULL)
    assert ok and wrench(f) == pytest.approx(want, abs=1e-9) and min(f) >= 0


def test_allocation_agrees_with_the_design_table_for_every_loss():
    """Where the table says a loss can be flown, the flight code finds motor thrusts for it."""
    table = json.loads((ROOT / "config/controllability.json").read_text())
    a, flown = Allocator(V), 0
    for key, row in table.items():
        lost = {int(i) for i in key.split(",")}
        if row["controllable"]:
            eff = [0.0 if i in lost else 1.0 for i in range(8)]
            for push in ((0, 0, 0), (0.6, 0, 0), (-0.6, 0, 0), (0, 0.6, 0), (0, -0.6, 0)):
                f, ok = a.solve((W * 1.06, *push), eff)
                assert ok and wrench(f)[:3] == pytest.approx((W * 1.06, *push[:2]), abs=1e-6), (key, push)
                assert all(f[i] == 0 for i in lost)
            flown += 1
    assert flown == 16


@pytest.mark.parametrize("lost", [(), (0,), (3,), (0, 3)])
def test_asking_too_much_never_sacrifices_level_flight(lost):
    """Out of strength, the drone gives up its heading first, then lift. It keeps turning the right way."""
    a, eff = Allocator(V), [0.0 if i in lost else 1.0 for i in range(8)]
    for lift in (0.6, 1.0, 1.3, 1.6, 2.5):
        for roll, pitch in ((1.5, 0), (-1.5, 0.5), (0, 1.5), (0.8, -1.2)):
            for yaw in (-0.6, 0, 0.6):
                f, _ = a.solve((lift * W, roll, pitch, yaw), eff)
                got = wrench(f)
                assert min(f) >= 0 and max(f) <= a.top + 1e-9
                assert got[1:3] == pytest.approx((roll, pitch), abs=1e-6)
                assert got[0] >= 0.5 * min(lift, 1.0) * W - 1e-6


class Closed:
    """Octocopter adapter and physics with perfect sensors."""

    def __init__(self):
        self.body, self.copter, self.health, self.wind = Body(V), Octocopter(V), list(FULL), (0, 0, 0)
        self.body.p = [0, 0, 40.0]
        self.body.rpm = [rpm_for(W / 8)] * 8

    def run(self, seconds, intent):
        self.copter.command(intent)
        rpm, b = [0] * 8, self.body
        for k in range(round(seconds * TICKS)):
            if k % 2 == 0:
                rpm = self.copter.control(b.q, b.w, b.v, b.rpm, 2 * DT)
            b.step(DT, rpm, self.health, self.wind, -1e9)
        return self


def test_reaches_the_asked_speed():
    c = Closed().run(6, MotionIntent(Kind.MOVE, 8, 0, 0))
    assert c.body.v == pytest.approx([8, 0, 0], abs=0.15)


@pytest.mark.parametrize("emergency,limit", [(False, 20), (True, 35)])
def test_tilt_limits(emergency, limit):
    c, worst = Closed().run(5, MotionIntent(Kind.MOVE, 8, 0, 0)), 0
    for _ in range(100):
        c.run(0.01, MotionIntent(Kind.MOVE, 0, 0, 0, emergency=emergency))
        worst = max(worst, degrees(tilt_of(c.body.q)))
    assert limit * 0.8 < worst < limit + 2


def test_hovers_in_wind_with_the_calculated_tilt():
    c = Closed()
    c.wind = (0, 13.0, 0)
    c.run(12, MotionIntent(Kind.MOVE))
    assert hypot(*c.body.v) < 0.1
    assert degrees(tilt_of(c.body.q)) == pytest.approx(degrees(atan(0.5 * AIR * V.drag_area_m2 * 169 / W)), abs=0.3)


def test_healthy_flight_raises_no_motor_alarm():
    c = Closed()
    for vx, vy, vz in ((8, 0, 2), (-8, 5, -2), (0, 0, 0), (0, -8, 3)):
        c.run(2, MotionIntent(Kind.MOVE, vx, vy, vz))
        assert c.copter.health is Health.OK


@pytest.mark.parametrize("motor", range(8))
def test_losing_any_motor_is_noticed_and_survived(motor):
    c = Closed().run(3, MotionIntent(Kind.MOVE, 5, 0, 0))
    c.health[motor] = 0.0
    c.run(0.4, MotionIntent(Kind.MOVE, 5, 0, 0))
    assert c.copter.health is Health.LOST and c.copter.lost == {motor}
    c.run(6, MotionIntent(Kind.MOVE, 0, 0, 0))
    assert hypot(*c.body.v) < 0.3 and degrees(tilt_of(c.body.q)) < 3


@pytest.mark.parametrize("motor", [None, 1, 6])
@pytest.mark.parametrize("off", [90, -90, 180])
def test_a_wrong_heading_does_not_disturb_the_flight(motor, off):
    """Turning round while flying and leaning must not tip the drone over, not even with a dead motor."""
    c = Closed().run(3, MotionIntent(Kind.MOVE, 6, 0, 0))
    if motor is not None:
        c.health[motor] = 0.0
        c.run(0.4, MotionIntent(Kind.MOVE, 6, 0, 0))
    worst = 0
    for _ in range(300):
        c.run(0.02, MotionIntent(Kind.MOVE, -5, 0, 0, yaw=radians(off)))
        worst = max(worst, degrees(tilt_of(c.body.q)))
    assert worst < 24 and c.body.v[0] == pytest.approx(-5, abs=0.3) and abs(c.body.v[2]) < 0.2


def test_weak_motor_is_noticed():
    c = Closed().run(2, MotionIntent(Kind.MOVE))
    c.health[3] = 0.6
    c.run(0.5, MotionIntent(Kind.MOVE))
    assert c.copter.health is Health.WEAK


@pytest.mark.parametrize("lost,health", [((0, 3), Health.LOST), ((0, 1), Health.UNCONTROLLABLE), ((0, 3, 5), Health.UNCONTROLLABLE)])
def test_several_lost_motors_follow_the_table(lost, health):
    c = Closed().run(2, MotionIntent(Kind.MOVE))
    for i in lost:
        c.health[i] = 0.0
    c.run(0.4, MotionIntent(Kind.MOVE))
    assert c.copter.health is health


def test_quaternion_order_and_direction():
    """w first, and a quarter turn left brings x (east) to y (north)."""
    assert rotate(from_yaw(radians(90)), (1, 0, 0)) == pytest.approx((0, 1, 0))
