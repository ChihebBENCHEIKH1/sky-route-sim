"""Command in plain words -> suggested steps -> checked mission.

`parse` stands in for a language model and may be replaced by one. `validate` trusts nothing it returns.
"""
import hashlib
import json
import re
from dataclasses import dataclass
from math import isfinite

from jsonschema import Draft202012Validator

from .config import ROOT

NUMBER = r"[-+]?\d+(?:\.\d+)?"
RETURN = r"(?:(?:return|come back|go back|fly back|head back)(?: to)?(?: the)?(?: home| base| launch| start)?|(?:go|fly|head) home)"
STOP = re.compile(r"^\W*(?:please\s+)?(?:emergency(?: stop)?|stop|halt|abort|land)(?:\s+(?:now|immediately|the drone))*\W*$", re.I)
FILLER = r"\b(?:avoid(?:ing)?(?: all| any)? (?:obstacles|buildings)|please|safely|carefully|directly)\b"
TRAVEL = r"\b(?:go|fly|travel|head|move|navigate|deliver|visit|stop)\b|\b(?:to|towards|over|via|at|the|a parcel|waypoint|point|coordinates)\b"
MAX_TEXT = 10_000
SCHEMA = Draft202012Validator(json.loads((ROOT / "schema/mission.schema.json").read_text()))


class MissionRejected(ValueError):
    pass


@dataclass(frozen=True)
class Step:
    x: float
    y: float
    name: str


@dataclass(frozen=True)
class Mission:
    id: str
    command: str
    steps: tuple


def home_name(district):
    return next(n for n, p in district.places.items() if p["kind"] == "pad")


def emergency_word(command):
    """Checked before anything else, so stopping never waits for a parser."""
    return bool(STOP.match(command))


def parse(command, district):
    """Fixed patterns in place of a language model. Returns the JSON text such a model would return."""
    targets = []

    def keep(step):
        targets.append(step)
        return f" #{len(targets) - 1} "

    home = home_name(district)
    text = re.sub(rf"\blat\w*\s*({NUMBER})\W+lon\w*\s*({NUMBER})", lambda m: keep({"lat": float(m[1]), "lon": float(m[2])}), command, flags=re.I)
    text = re.sub(rf"\(\s*({NUMBER})\s*,\s*({NUMBER})\s*\)", lambda m: keep({"east": float(m[1]), "north": float(m[2])}), text)
    for name in sorted(district.places, key=len, reverse=True):
        text = re.sub(rf"\b{re.escape(name)}\b", lambda m, n=name: keep({"place": n}), text, flags=re.I)

    def answer(steps, reason=""):
        return json.dumps({"outcome": "cannot_plan" if reason else "plan", "reason": reason[:200], "steps": [] if reason else steps})

    start = re.search(r"\bfrom\s+#(\d+)", text)
    if start:
        if targets[int(start[1])] != {"place": home}:
            return answer([], f"the drone starts at {home}")
        text = text.replace(start[0], " ", 1)
    steps = []
    for clause in re.split(r"\b(?:and then|then|and)\b|[,;.!]", text):
        clause = re.sub(FILLER, " ", clause, flags=re.I).strip()
        if re.fullmatch(RETURN, clause, flags=re.I):
            steps.append({"action": "return_home"})
            continue
        steps += [{"action": "goto", **targets[int(k)]} for k in re.findall(r"#(\d+)", clause)]
        rest = re.sub(r"\W+", " ", re.sub(rf"#\d+|{TRAVEL}", " ", clause, flags=re.I)).strip()
        if rest or (clause and "#" not in clause):
            return answer([], f"I do not understand \"{clause.strip()}\"" if "#" not in clause else f"I do not understand \"{rest}\"")
    return answer(steps, "" if steps else "no destination given")


def _refuse_constant(name):
    raise MissionRejected(f"{name} is not a coordinate")


def _unique(pairs):
    if len({k for k, _ in pairs}) != len(pairs):
        raise MissionRejected("the same field appears twice")
    return dict(pairs)


def validate(text, command, district, lim):
    """Returns a Mission, or raises MissionRejected. A bad step rejects everything: nothing is trimmed to fit."""
    if len(text) > MAX_TEXT:
        raise MissionRejected("the answer is too long")
    try:
        data = json.loads(text, parse_constant=_refuse_constant, object_pairs_hook=_unique)
    except json.JSONDecodeError as e:
        raise MissionRejected(f"not valid JSON: {e}") from None
    problem = next(iter(SCHEMA.iter_errors(data)), None)
    if problem:
        raise MissionRejected(f"wrong shape: {problem.message[:200]}")
    if data["outcome"] == "cannot_plan":
        raise MissionRejected("wrong shape: a refusal with steps" if data["steps"] else f"cannot plan: {data['reason']}")
    if not data["steps"]:
        raise MissionRejected("a plan without steps")

    numbers = [float(n) for n in re.findall(NUMBER, command)]
    pairs = set(zip(numbers, numbers[1:]))
    words = command.casefold()
    home = home_name(district)
    steps = []
    for s in data["steps"]:
        if s["action"] == "return_home":
            p, name = district.places[home], home
            if not re.search(rf"\b{RETURN}\b", command, re.I):
                raise MissionRejected("a return was never mentioned in the command")
            x, y = p["x"], p["y"]
        elif "place" in s:
            name = s["place"]
            if name not in district.places:
                raise MissionRejected(f"{name} is not on the map")
            if name.casefold() not in words:
                raise MissionRejected(f"{name} was never mentioned in the command")
            x, y = district.places[name]["x"], district.places[name]["y"]
        else:
            pair = (s["east"], s["north"]) if "east" in s else (s["lat"], s["lon"])
            if not all(isfinite(n) for n in pair):
                raise MissionRejected("a coordinate is not finite")
            if pair not in pairs:
                raise MissionRejected(f"{pair} was never mentioned in the command")
            if "lat" in s and not (abs(pair[0]) <= 90 and abs(pair[1]) <= 180):
                raise MissionRejected(f"{pair} is outside the map")
            x, y = pair if "east" in s else district.frame.to_local(*pair)
            name = f"({x:.0f}, {y:.0f})"
        if max(abs(x), abs(y)) > lim.waypoint_m:
            raise MissionRejected(f"{name} is outside the {lim.waypoint_m:.0f} m limit")
        why = district.why_not_land(x, y, lim.landing_clear_m)
        if why:
            raise MissionRejected(f"cannot land at {name}: {why}" if "no-fly" not in why else f"{name} is inside a no-fly area")
        steps.append(Step(float(x), float(y), name))
    digest = hashlib.sha256(json.dumps([command, data], sort_keys=True).encode()).hexdigest()
    return Mission(digest[:12], command, tuple(steps))
