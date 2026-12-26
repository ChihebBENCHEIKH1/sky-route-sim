"""The flight log: enough to show the flight again without calculating any physics."""
import hashlib
import json
from pathlib import Path

from .config import ROOT

SCHEMA = json.loads((ROOT / "schema/telemetry.json").read_text())
FIELDS = SCHEMA["frames"]


class Recorder:
    def __init__(self):
        self.rows = {k: [] for k in FIELDS}

    def add(self, **values):
        for k, column in self.rows.items():
            column.append(values[k])

    def frames(self):
        import numpy as np      # only here and below: the website flies without it, and loads 3 MB less
        return {k: np.array(v, dtype=FIELDS[k]["type"]) for k, v in self.rows.items()}


def digest(frames, events):
    """One fingerprint for the whole flight."""
    h = hashlib.sha256()
    for k in sorted(frames):
        h.update(k.encode() + frames[k].tobytes())
    h.update(json.dumps(events, sort_keys=True).encode())
    return h.hexdigest()


def save_run(run, folder):
    import numpy as np
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(folder / "frames.npz", **run.frames)
    (folder / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in run.events))
    (folder / "manifest.json").write_text(json.dumps(run.manifest, indent=1) + "\n")


def load_run(folder):
    import numpy as np
    folder = Path(folder)
    with np.load(folder / "frames.npz") as z:
        frames = {k: z[k] for k in z.files}
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
    return json.loads((folder / "manifest.json").read_text()), frames, events
