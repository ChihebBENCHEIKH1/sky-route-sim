"""Works out which motor losses the drone survives, and writes config/controllability.json.

Every loss of one or two motors is solved as a small optimisation problem: how much can the
remaining motors lift while staying level, and how hard can they still turn the drone?
It also compares airframes, which is why this project uses eight motors.

Run: python design/controllability.py [--check]
"""
import json
import sys
from itertools import combinations
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from sky_route_sim.allocation import effect_rows, spins  # noqa: E402
from sky_route_sim.config import ROOT, vehicle  # noqa: E402

LIFT_NEEDED = 1.15        # times the weight: enough to stay level at the 20 degree tilt limit, and brake a descent
AUTHORITY_NEEDED = 0.10   # share of the healthy turning strength left on the weakest axis


def margins(v, lost, spin=None):
    """(level lift as a multiple of the weight, turning strength left on the weakest axis)."""
    b = np.array(effect_rows(v))
    if spin:
        b[3] = [v.torque_per_thrust_m * s for s in spin]
    top = v.thrust_to_weight / v.motors
    bounds = [(0, 0 if i in lost else top) for i in range(v.motors)]
    level = linprog(-b[0], A_eq=b[1:], b_eq=[0, 0, 0], bounds=bounds)
    lift = max(0.0, -level.fun) if level.success else 0.0

    def strength(limits):
        found = []
        for axis in (1, 2, 3):
            others = [k for k in (1, 2, 3) if k != axis]
            for sign in (1, -1):
                r = linprog(-sign * b[axis], A_eq=b[[0, *others]], b_eq=[1, 0, 0], bounds=limits)
                found.append(-r.fun if r.success else 0.0)
        return found

    healthy = strength([(0, top)] * v.motors)
    left = strength(bounds)
    return lift, max(0.0, min(a / h for a, h in zip(left, healthy)))


def table(v):
    rows = {}
    for n in (1, 2):
        for lost in combinations(range(v.motors), n):
            lift, authority = margins(v, lost)
            rows[",".join(map(str, lost))] = {
                "lift": round(lift, 3), "authority": round(authority, 3),
                "controllable": bool(lift >= LIFT_NEEDED and authority >= AUTHORITY_NEEDED)}
    return rows


def compare():
    base = vars(vehicle())
    frames = {"quadcopter": [1, -1] * 2, "hexacopter": [1, -1] * 3, "octocopter": spins(vehicle())}
    print("Worst case after losing one motor (thrust is twice the weight)")
    for name, spin in frames.items():
        v = SimpleNamespace(**{**base, "motors": len(spin)})
        worst = [margins(v, (i,), spin) for i in range(v.motors)]
        print(f"  {name:11} level lift {min(w[0] for w in worst):4.2f} x weight, turning strength left {min(w[1] for w in worst):4.0%}")


if __name__ == "__main__":
    compare()
    rows = table(vehicle())
    pairs = [r for k, r in rows.items() if "," in k]
    print(f"  two motors lost: {sum(r['controllable'] for r in pairs)} of {len(pairs)} pairs stay controllable")
    path = ROOT / "config" / "controllability.json"
    text = json.dumps(rows, indent=1) + "\n"
    if "--check" in sys.argv:
        raise SystemExit(0 if path.read_text() == text else "config/controllability.json is out of date")
    path.write_text(text)
