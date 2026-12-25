"""Whole flights: every scenario, repeatability, and what the fault detection makes of them."""
import json
import os
import subprocess
import sys

import numpy as np
import pytest

from sky_route_sim.config import ROOT
from sky_route_sim.scenario import check, load_all, names
from sky_route_sim.simulation import fly
from sky_route_sim.telemetry import load_run, save_run

SCENARIOS = load_all()


@pytest.mark.parametrize("name", names())
def test_scenario(name):
    problems = check(SCENARIOS[name], fly(SCENARIOS[name]))
    assert not problems, problems


def digest(name, *extra, hashseed="0"):
    out = subprocess.run([sys.executable, "-m", "sky_route_sim", "hash", name, *extra], cwd=ROOT, capture_output=True, text=True, check=True,
                         env={**os.environ, "PYTHONPATH": "src", "PYTHONHASHSEED": hashseed})
    return out.stdout.strip()


def test_same_seed_same_flight_even_when_the_computer_is_slow():
    """Separate processes, another hash seed, and random pauses: the log must not change."""
    first = digest("S7")
    assert len(first) == 64
    assert digest("S7", "--pauses", hashseed="123") == first
    assert digest("S7", "--seed", "99") != first


def test_faults_are_found_by_measuring_not_by_being_told():
    for name in ("S0", "S1", "S2", "S3a"):
        run = fly(SCENARIOS[name])
        assert not [e for e in run.events if e["event"] == "detected" and e["what"] == "motor"], name
    run = fly(SCENARIOS["S4b"])
    injected = next(e for e in run.events if e["event"] == "injected")
    found = next(e for e in run.events if e["event"] == "detected")
    assert 0.1 < found["t"] - injected["t"] < 0.5


def test_measured_position_is_not_the_true_one():
    f = fly(SCENARIOS["S0"]).frames
    gap = np.linalg.norm(f["est_p"] - f["p"], axis=1)
    assert 0.05 < gap.mean() < 1.5


def test_log_is_complete_and_survives_saving(tmp_path):
    run = fly(SCENARIOS["S4b"])
    save_run(run, tmp_path)
    manifest, frames, events = load_run(tmp_path)
    assert manifest["quaternion"] == "w, x, y, z" and manifest["rate_hz"] == 50
    assert all(np.array_equal(frames[k], run.frames[k]) for k in run.frames) and events == run.events
    n = len(frames["t"])
    assert all(len(v) == n and np.isfinite(v).all() for k, v in frames.items() if v.dtype.kind == "f")
    assert np.allclose(np.diff(frames["t"]), 0.02)
    assert np.allclose(np.linalg.norm(frames["q"], axis=1), 1, atol=1e-6)
    speed = np.linalg.norm(np.diff(frames["p"], axis=0) * 50, axis=1)
    flying = frames["height"][1:] > 0.5
    assert np.abs(speed - np.linalg.norm(frames["v"], axis=1)[1:])[flying].max() < 0.1
    schema = json.loads((ROOT / "schema/telemetry.json").read_text())["frames"]
    assert {k: [*v.shape[1:]] for k, v in frames.items()} == {k: s["shape"] for k, s in schema.items()}


@pytest.mark.parametrize("seed", range(1, 9))
def test_other_seeds_and_other_drones(seed):
    """A small sample. `python -m sky_route_sim montecarlo` runs 200."""
    name = ("S1", "S3a", "S4b", "S7")[seed % 4]
    problems = check(SCENARIOS[name], fly(SCENARIOS[name], seed=seed, vary=0.2))
    assert not problems, problems
