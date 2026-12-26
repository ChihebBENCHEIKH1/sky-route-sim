"""Command line: fly scenarios, check them, and repeat them with other seeds."""
import argparse
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from statistics import median

from .config import ROOT
from .scenario import check, load_all
from .simulation import fly
from .telemetry import save_run


def _one(job):
    name, seed, vary, save = job
    scenario = load_all()[name]
    run = fly(scenario, seed=seed, vary=vary)
    if save:
        save_run(run, ROOT / "runs" / name)
    return name, seed, check(scenario, run), run.result


def _pool(jobs):
    with ProcessPoolExecutor(max(1, (os.cpu_count() or 2) - 6)) as pool:       # leaves room for the rest of the computer
        yield from pool.map(_one, jobs)


def main(argv=None):
    p = argparse.ArgumentParser(prog="sky_route_sim", description=__doc__)
    sub = p.add_subparsers(dest="what", required=True)
    s = sub.add_parser("scenarios", help="fly every scenario and save the logs in runs/")
    s.add_argument("--check", action="store_true", help="exit with an error when one does not pass")
    s.add_argument("--only", nargs="*")
    m = sub.add_parser("montecarlo", help="repeat with other seeds and drones that differ from what the controller expects")
    m.add_argument("--runs", type=int, default=200)
    m.add_argument("--vary", type=float, default=0.2)
    m.add_argument("--first-seed", type=int, default=1000)
    m.add_argument("--only", nargs="*", default=["S0", "S1", "S2", "S3a", "S4a", "S4b", "S4c", "S7"])
    h = sub.add_parser("hash", help="print the fingerprint of one flight")
    h.add_argument("name")
    h.add_argument("--seed", type=int)
    h.add_argument("--pauses", action="store_true", help="add random real-time pauses, which must change nothing")
    a = p.parse_args(argv)
    if a.what == "hash":
        print(fly(load_all()[a.name], seed=a.seed, pauses=a.pauses).manifest["sha256"])
        return 0
    if a.what == "scenarios":
        failed = 0
        for name, _, problems, r in _pool([(n, None, 0.0, True) for n in (a.only or load_all())]):
            failed += bool(problems)
            print(f"{'FAIL' if problems else 'ok  '} {name:4} {r['seconds']:5.0f} s  {' > '.join(r['states'][1:]) or 'stayed on the ground'}")
            for text in problems:
                print(f"          {text}")
        return int(a.check and failed > 0)
    jobs = [(a.only[i % len(a.only)], a.first_seed + i, a.vary, False) for i in range(a.runs)]
    groups, failed = {}, 0
    for name, seed, problems, r in _pool(jobs):
        g = groups.setdefault(name, {"n": 0, "bad": 0, "touch": [], "gap": [], "off": []})
        g["n"] += 1
        g["touch"].append(r["touchdown_ms"])
        g["off"].append(r["path_error"])
        if r["closest_obstacle"] is not None:
            g["gap"].append(r["closest_obstacle"])
        if problems:
            g["bad"] += 1
            failed += 1
            print(f"FAIL {name} seed {seed}: {'; '.join(problems)}")
    print(f"\n{'':4} {'passed':>9} {'touchdown m/s':>21} {'off route m':>19} {'closest m':>10}")
    for name, g in groups.items():
        gap = f"{min(g['gap']):.1f}" if g["gap"] else "-"
        print(f"{name:4} {g['n'] - g['bad']:4d}/{g['n']:<4d} median {median(g['touch']):4.2f} max {max(g['touch']):4.2f}"
              f"  median {median(g['off']):4.1f} max {max(g['off']):4.1f} {gap:>9}")
    print(f"{len(jobs) - failed} of {len(jobs)} flights passed")
    return int(failed > 0)


if __name__ == "__main__":
    sys.exit(main())
