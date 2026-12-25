"""The planning layer as the flight sees it: it answers late, and it may die or hang."""
from .intent import TICKS, Heartbeat
from .mission import MissionRejected, emergency_word, parse, validate


class Planner:
    def __init__(self, command, district, lim, answer=None, thinks_s=1.5):
        self.command, self.district, self.lim = command, district, lim
        self.answer, self.ready = answer, int(thinks_s * TICKS)      # a scripted answer stands in for a bad parser
        self.mission = None
        self.done = False

    @property
    def stop(self):
        return emergency_word(self.command)

    def work(self, tick, condition):
        """One round of the planner's own loop. The heartbeat is its last line, so a hung planner sends none.

        Returns (new mission, heartbeat, reason for a refusal).
        """
        if condition != "ok":
            return None, None, None
        new = refusal = None
        if not self.done and tick >= self.ready:
            self.done = True
            try:
                text = self.answer if self.answer is not None else parse(self.command, self.district)
                new = self.mission = validate(text, self.command, self.district, self.lim)
            except MissionRejected as e:
                refusal = str(e)
        return new, Heartbeat(tick, self.mission.id) if self.mission else None, refusal
