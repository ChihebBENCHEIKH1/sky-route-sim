"""A flight that somebody watches and disturbs while it happens, as the website does."""
import json
import random

import pytest

from sky_route_sim.live import COLUMNS, Live
from sky_route_sim.scenario import load_all
from sky_route_sim.simulation import fly

COMMAND = "fly from Harbor Pad to Hilltop Clinic, avoid obstacles"


def rows(numbers):
    n = len(COLUMNS)
    assert len(numbers) % n == 0
    return [dict(zip(COLUMNS, numbers[i:i + n])) for i in range(0, len(numbers), n)]


def watch(live, faults=(), piece=1.0):
    """Flies to the end in small pieces. Each fault is (seconds, event)."""
    seen, news, t, waiting = [], [], 0.0, sorted(faults, key=lambda f: f[0])
    while not live.over:
        while waiting and waiting[0][0] <= t:
            live.disturb(waiting.pop(0)[1])
        t += piece
        numbers, told = live.advance(t)
        seen += rows(numbers)
        news += told
        assert t < 430, "never ended"
    return seen, news


def test_watching_in_pieces_does_not_change_the_flight():
    whole = fly(load_all()["S0"])
    live = Live(COMMAND, seed=1)
    seen, news = watch(live, piece=0.3)
    assert len(seen) == len(whole.frames["t"])
    assert [seen[-1][k] for k in "xyz"] == pytest.approx(whole.frames["p"][-1].tolist(), abs=1e-3)
    assert news == whole.events
    assert live.result == whole.result


def test_a_fault_added_in_flight_is_the_same_as_one_on_the_timetable():
    planned = fly(load_all()["S4b"])
    at = next(e for e in planned.events if e["event"] == "injected")
    seen, news = watch(Live(COMMAND, seed=1), [(at["t"], {"type": "motor", "motor": at["motor"], "thrust": at["thrust"]})], piece=0.02)
    assert [e["what"] for e in news if e["event"] == "state"] == [e["what"] for e in planned.events if e["event"] == "state"]
    assert abs(len(seen) - len(planned.frames["t"])) < 100


def test_advance_goes_exactly_as_far_as_asked():
    live = Live(COMMAND, seed=1)
    assert rows(live.advance(1.0)[0])[-1]["t"] == pytest.approx(1.0, abs=0.021)
    assert live.advance(1.0)[0] == []
    assert rows(live.advance(1.5)[0])[0]["t"] == pytest.approx(1.02, abs=0.021)


def test_a_command_that_makes_no_sense_never_starts_a_motor():
    live = Live("fly to Atlantis", seed=1)
    seen, news = watch(live)
    assert live.refusal and "Atlantis" in live.refusal
    assert max(r["rpm0"] for r in seen) == 0
    assert seen[-1]["t"] < 3                                      # nobody wants to wait 20 seconds to read why


def test_hitting_something_ends_the_flight():
    """The simulator has no collision physics, so what follows a hit would be made up."""
    live = Live(COMMAND, seed=1)
    _, news = watch(live, [(40, {"type": "obstacle", "ahead_m": 3, "radius_m": 3})], piece=0.02)
    assert news[-1]["event"] == "crash" and news[-1]["what"] == "obstacle"
    assert live.result["crash"]["speed"] > 3


def test_only_known_faults_with_sane_numbers():
    live = Live(COMMAND, seed=1)
    for bad in ({"type": "aliens"}, {"type": "motor", "motor": 8, "thrust": 0}, {"type": "motor", "motor": -1, "thrust": 0}, {"type": "motor", "motor": 0, "thrust": 2}):
        with pytest.raises(ValueError):
            live.disturb(bad)


def test_fog_can_lift_again():
    live = Live(COMMAND, seed=1)
    seen, _ = watch(live, [(30, {"type": "fog", "range_m": 6, "ramp_s": 4}), (45, {"type": "fog", "range_m": 1000, "ramp_s": 4})])
    assert min(r["visibility"] for r in seen) < 7
    assert seen[-1]["visibility"] == pytest.approx(1000)
    assert live.result["landed_at"] in ("Hilltop Clinic", "Harbor Pad")


ANYTHING = [{"type": "gust", "add": [9, -9], "lasts_s": 8}, {"type": "wind", "to": [-6, 5], "ramp_s": 4}, {"type": "fog", "range_m": 6, "ramp_s": 5},
            {"type": "fog", "range_m": 1000, "ramp_s": 5}, {"type": "obstacle", "ahead_m": 20, "radius_m": 3}, {"type": "obstacle", "ahead_m": 8, "radius_m": 3},
            {"type": "power"}, {"type": "planner", "is": "frozen"}, {"type": "scan"}, {"type": "position"}, {"type": "order", "is": "LAND"},
            *({"type": "motor", "motor": k, "thrust": 0.0} for k in range(8))]


@pytest.mark.parametrize("seed", range(12))
def test_any_mix_of_faults_at_any_moment_ends_somehow(seed):
    """A visitor clicks what they like, also on the ground, twice, or during the landing."""
    dice = random.Random(seed)
    faults = [(dice.uniform(0, 170), dice.choice(ANYTHING)) for _ in range(dice.randint(1, 9))]
    live = Live(COMMAND, seed=seed)
    seen, news = watch(live, faults)
    assert live.over and live.result["end_state"] in ("LANDED", "PREFLIGHT") or live.result["crash"] or live.result["seconds"] > 400
    json.dumps([news, live.result])                               # the page gets it as JSON
