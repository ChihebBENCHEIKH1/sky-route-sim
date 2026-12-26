"""Scenario files and the conditions a flight must meet to pass."""
import json
from math import radians, tan

import numpy as np

from .config import G, ROOT, limits
from .core import stop_distance
from .intent import TICKS
from .states import State

BRAKING = G * tan(radians(limits().tilt_deg))


def load_all():
    return {s["id"]: s for s in (json.loads(f.read_text()) for f in sorted((ROOT / "scenarios").glob("*.json")))}


def names():
    return list(load_all())


def _in_order(wanted, seen):
    rest = iter(seen)
    return all(w in rest for w in wanted)


def check(scenario, run):
    """A list of everything that is wrong with a flight. Empty means it passed."""
    want, r, f, bad = scenario["expect"], run.result, run.frames, []

    def need(ok, text):
        if not ok:
            bad.append(text)

    states = want["states"]
    if run.manifest["vary"] == 0:         # a heavier drone hardly feels a gust that makes the normal one slow down
        states = want.get("states_as_designed", states)
    need(_in_order(states, r["states"]), f"states {r['states']} do not contain {states}")
    need(len(r["states"]) <= 12, f"{len(r['states'])} state changes: it cannot make up its mind")
    for s in want.get("never", []):
        need(s not in r["states"], f"was in {s}")
    if not want.get("may_crash"):
        need(r["crash"] is None, f"crashed: {r['crash']}")
    if "refused" in want:
        need(any(want["refused"] in x for x in r["refused"]), f"not refused: {r['refused']}")
        need(float(f["rpm"].max()) == 0, "motors started")
        return bad
    allowed = limits().cruise_ms * limits().speed_slack
    need(r["top_speed"] <= allowed or r["states"][-2] in ("TERMINATE", "LAND_NOW"), f"flew {r['top_speed']:.2f} m/s, allowed {allowed:.2f}")
    if "land_at" in want:
        near = limits().position_error_m          # nobody can land better than the position is measured
        if run.manifest["vary"] == 0:
            near = want.get("within_m_as_designed", near)
        need(r["landing_error_m"] <= near, f"landed {r['landing_error_m']:.2f} m from {r['landed_at']}")
        need(want["land_at"] in ("any", r["landed_at"]), f"landed at {r['landed_at']}")
    need(r["touchdown_ms"] <= want.get("touchdown_ms", limits().touchdown_ms), f"touched down at {r['touchdown_ms']:.2f} m/s")
    if "path_error_m" in want:
        need(r["path_error"] <= want["path_error_m"], f"{r['path_error']:.2f} m off the route")
    if "obstacle_m" in want:
        need(r["closest_obstacle"] is not None and r["closest_obstacle"] >= want["obstacle_m"], f"obstacle at {r['closest_obstacle']} m")
    if "chute_s" in want:
        need(r["chute_after"] is not None and r["chute_after"] <= want["chute_s"], f"parachute after {r['chute_after']} s")
    if want.get("stops_in_sight"):
        lim, thick = limits(), f["visibility"] < 14
        need(thick.sum() > 500, "never flew in fog")
        speed = np.hypot(f["v"][thick, 0], f["v"][thick, 1])
        spare = f["visibility"][thick] - stop_distance(speed, BRAKING, lim)
        r["fog_spare_m"] = float(spare.min())
        need(r["fog_spare_m"] >= 1.0, f"only {r['fog_spare_m']:.2f} m between stopping and the edge of sight")
    if "detect_s" in want:
        start = next(e["tick"] for e in run.events if e["event"] == "injected" and e["what"] in ("motor", "power"))
        found = [e["tick"] for e in run.events if e["event"] == "detected"]
        need(found and (found[0] - start) / TICKS <= want["detect_s"], f"fault found at {found}, happened at {start}")
    return bad
