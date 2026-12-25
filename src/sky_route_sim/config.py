"""Loads the two files that hold every size and every limit."""
import json
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
G = 9.81
AIR = 1.225


def load(name):
    return SimpleNamespace(**json.loads((ROOT / "config" / f"{name}.json").read_text()))


def vehicle():
    return load("octocopter")


def limits():
    return load("limits")
