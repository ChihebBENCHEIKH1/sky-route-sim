"""Every state with every combination of conditions: about 400,000 cases."""
from itertools import product

import pytest

from sky_route_sim.intent import Health, Order
from sky_route_sim.states import FINAL, RANK, Conditions, State, Wait, decide

FLAGS = list(product((False, True), repeat=8))
S = State


def everything():
    for wait, motor, battery, order in product(Wait, Health, (0, 1, 2), Order):
        for f in FLAGS:
            yield Conditions(wait, motor, battery, order, *f)


def test_every_combination_has_one_answer_and_never_relaxes_a_final_state():
    seen = 0
    for c in everything():
        for state in S:
            new, reason = decide(state, c)
            seen += 1
            assert isinstance(new, S) and reason
            if RANK[state] >= FINAL:
                assert RANK[new] > RANK[state] or new is state, (state, new, c)
            if state is S.LANDED:
                assert new is S.LANDED
            if state is S.TERMINATE:
                assert new in (S.TERMINATE, S.LANDED)
            if state is S.PREFLIGHT:
                assert new in (S.PREFLIGHT, S.TAKEOFF)
            elif state not in (S.LANDED, S.TERMINATE) and (c.order is Order.TERMINATE or c.motor is Health.UNCONTROLLABLE):
                assert new is S.TERMINATE
            assert decide(state, c) == (new, reason)
    assert seen == len(FLAGS) * 4 * 4 * 3 * 3 * len(S)


def ok(**kw):
    return Conditions(**{**dict(wait=Wait.NONE, motor=Health.OK, battery=0, order=Order.NONE, position_lost=False, fence=False,
                                slow=False, avoid=False, mission=True, up=True, arrived=False, down=False), **kw})


@pytest.mark.parametrize("state,change,expected", [
    (S.PREFLIGHT, {}, S.TAKEOFF),
    (S.PREFLIGHT, {"mission": False}, S.PREFLIGHT),
    (S.PREFLIGHT, {"motor": Health.WEAK}, S.PREFLIGHT),
    (S.PREFLIGHT, {"battery": 1}, S.PREFLIGHT),
    (S.TAKEOFF, {"up": False}, S.TAKEOFF),
    (S.TAKEOFF, {}, S.CRUISE),
    (S.CRUISE, {"slow": True}, S.SLOW),
    (S.SLOW, {}, S.CRUISE),
    (S.CRUISE, {"avoid": True, "slow": True}, S.AVOID),
    (S.AVOID, {}, S.CRUISE),
    (S.CRUISE, {"wait": Wait.HOLD, "avoid": True}, S.HOLD),
    (S.HOLD, {}, S.CRUISE),
    (S.HOLD, {"wait": Wait.HOME}, S.RTL),
    (S.HOLD, {"wait": Wait.SITE}, S.DIVERT),
    (S.RTL, {}, S.RTL),
    (S.CRUISE, {"motor": Health.WEAK}, S.RTL),
    (S.CRUISE, {"motor": Health.LOST}, S.DIVERT),
    (S.RTL, {"motor": Health.LOST}, S.DIVERT),
    (S.LANDING, {"wait": Wait.HOME}, S.LANDING),
    (S.CRUISE, {"arrived": True}, S.LANDING),
    (S.CRUISE, {"battery": 1}, S.RTL),
    (S.DIVERT, {"battery": 2}, S.LAND_NOW),
    (S.CRUISE, {"fence": True}, S.RTL),
    (S.CRUISE, {"position_lost": True}, S.LAND_NOW),
    (S.CRUISE, {"order": Order.LAND}, S.LAND_NOW),
    (S.CRUISE, {"order": Order.TERMINATE}, S.TERMINATE),
    (S.LAND_NOW, {"motor": Health.UNCONTROLLABLE}, S.TERMINATE),
    (S.LANDING, {"down": True}, S.LANDED),
    (S.TERMINATE, {"down": True}, S.LANDED),
    (S.CRUISE, {"down": True}, S.CRUISE),
])
def test_moves_that_matter(state, change, expected):
    assert decide(state, ok(**change))[0] is expected
