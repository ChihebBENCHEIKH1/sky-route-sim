"""One flight that somebody watches, and may disturb while it happens. The website runs this file in the browser.

It adds nothing to the flight: the same loop as `fly`, taken a few steps at a time.
"""
import json

from .intent import TICKS
from .simulation import flight

COLUMNS = ("t", "x", "y", "z", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "windx", "windy", "windz", "visibility", "state", "battery", "height", "nearest", "chute",
           *(f"rpm{i}" for i in range(8)), *(f"turns{i}" for i in range(8)), *(f"motor{i}" for i in range(8)))


class Live:
    def __init__(self, command, seed=1):
        self._flight = flight({"id": "live", "title": "Live", "command": command}, seed)
        self._now, self._told = next(self._flight), 0
        self._sent = 0
        self.over, self.refusal, self.result = False, None, None

    @property
    def t(self):
        return self._now.log.rows["t"][-1]

    @property
    def reason(self):
        return self._now.core.reason

    @property
    def route(self):
        return self._now.route

    @property
    def seen(self):
        """What the distance sensor saw last, as x, y on the map."""
        scan, pose = self._now.core.scan, self._now.core.pose
        return [round(a, 2) for dx, dy in scan.hits for a in (pose.x + dx, pose.y + dy)] if scan and pose else []

    def disturb(self, fault):
        """Something goes wrong from now on."""
        self._now.faults.add({**fault, "at": self.t})

    def advance(self, until):
        """Flies on until that second. Returns the new log rows, one after another, and the new events."""
        while not self.over and self.t < until - 1e-9:
            try:
                self._now = next(self._flight)
            except StopIteration:
                self.over = True
            self._look_for_the_end()
        rows, first, self._sent = self._now.log.rows, self._sent, len(self._now.log.rows["t"])
        numbers = []
        for i in range(first, self._sent):
            numbers += rows["t"][i], *rows["p"][i], *rows["q"][i], *rows["v"][i], *rows["wind"][i]
            numbers += (rows[k][i] for k in ("visibility", "state", "battery", "height", "nearest", "chute"))
            numbers += *rows["rpm"][i], *rows["turns"][i], *rows["motor"][i]
        news, self._told = self._now.events[self._told:], len(self._now.events)
        return numbers, news

    def advance_json(self, until):
        numbers, news = self.advance(until)
        return numbers, json.dumps({"news": news, "reason": self.reason, "route": self.route, "seen": self.seen, "over": self.over, "result": self.result, "refusal": self.refusal})

    def _look_for_the_end(self):
        """Nothing real follows a refused command or a hit: the simulator has no collision physics."""
        for e in self._now.events[self._told:]:
            if e["event"] == "refused":
                self.refusal = e["reason"]
            if e["event"] in ("refused", "crash"):
                self.over = True
        if self.over:
            self.result = self._now.result()
