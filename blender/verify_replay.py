"""Does the 3D scene, and the finished video, show what the flight log says?

    python3 blender/verify_replay.py            # everything
    python3 blender/verify_replay.py --scene    # without the video

Blender is asked where things ended up. The expected answer is calculated here from the raw log, without using the scene's code.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from math import cos, pi, sin
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import render  # noqa: E402
import storyboard as board  # noqa: E402

ROOT = HERE.parent
VIDEO = ROOT / "renders/sky-route-sim.mp4"
EVERY = 12                    # frames between two checks, about half a second
PLACE_M, TURN = 0.001, 1e-4


def raw(flight):
    """The log as it lies on the disk, with its fingerprint calculated again."""
    folder = ROOT / "runs" / flight
    with np.load(folder / "frames.npz") as z:
        frames = {k: z[k] for k in z.files}
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
    h = hashlib.sha256()
    for k in sorted(frames):
        h.update(k.encode() + frames[k].tobytes())
    h.update(json.dumps(events, sort_keys=True).encode())
    return frames, events, json.loads((folder / "manifest.json").read_text()), h.hexdigest()


def turned(q):
    """Rotation matrix from (w, x, y, z)."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def inside(points, ring):
    """Which of these (x, y) points lie inside the ring."""
    x, y, hit = points[:, 0], points[:, 1], np.zeros(len(points), bool)
    for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
        cross = (y1 > y) != (y2 > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            hit ^= cross & (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1)
    return hit


def wanted(shot):
    ks = set(range(0, shot.frames, EVERY)) | {shot.frames - 1}
    row = board.rows(shot)
    f = board.log(shot.flight).frames
    for name in ("motor", "state", "chute"):                       # both sides of every change
        value = f[name][row].reshape(len(row), -1)
        if name == "chute":
            value = value > 0.01
        for k in np.flatnonzero((value[1:] != value[:-1]).any(1)):
            ks |= {int(k), int(k) + 1}
    rpm = f["rpm"][row]                                            # and the propellers closest to the speed where blades become a disc
    for near in (np.where(rpm > 700, rpm, np.inf), np.where(rpm <= 700, -rpm, np.inf)):
        ks.add(int(near.min(1).argmin()))
    return sorted(ks)


def ask_blender(shot, folder):
    out = Path(folder) / f"{shot.name}.json"
    done = subprocess.run([render.blender(), "-b", "--factory-startup", "--python-exit-code", "3", "--python", str(HERE / "scene.py"), "--", shot.name,
                           "--frames", ",".join(map(str, wanted(shot))), "--report", str(out)], capture_output=True, text=True)
    if done.returncode:
        raise SystemExit(f"{shot.name}: Blender failed\n{done.stdout[-1500:]}{done.stderr[-1500:]}")
    return json.loads(out.read_text())


def check_shot(shot, answer, city):
    f, events, about, _ = raw(shot.flight)
    v, bad = about["vehicle"], []
    appears = next((e["t"] for e in events if e.get("what") == "obstacle"), None)
    first, step = round(shot.start * about["rate_hz"]), shot.speed * about["rate_hz"] / board.FPS
    worst = {"position mm": 0.0, "attitude": 0.0, "rotor axis mm": 0.0}

    def need(ok, what):
        if not ok:
            bad.append(f"{shot.name} frame {x['frame']}: {what}")
    for x in answer["frames"]:
        row = min(first + round(step * x["frame"]), len(f["t"]) - 1)
        need(x["row"] == row, f"shows row {x['row']}, not {row}")
        m = np.array(x["matrix"])
        off, twist = np.linalg.norm(m[:3, 3] - f["p"][row]), np.abs(m[:3, :3] - turned(f["q"][row].astype(float))).max()
        worst["position mm"], worst["attitude"] = max(worst["position mm"], off * 1000), max(worst["attitude"], twist)
        need(off < PLACE_M, f"the drone is {off * 1000:.1f} mm away from its logged place")
        need(twist < TURN, f"the drone is turned wrong ({twist:.4f})")
        for i in range(v["motors"]):
            a = 2 * pi * (i + 0.5) / v["motors"]
            place = f["p"][row] + turned(f["q"][row].astype(float)) @ [v["arm_m"] * cos(a), v["arm_m"] * sin(a), v["rotor_height_m"]]
            away = np.linalg.norm(np.array(x["axles"][i]) - place)
            worst["rotor axis mm"] = max(worst["rotor axis mm"], away * 1000)
            need(away < PLACE_M, f"propeller {i} is {away * 1000:.1f} mm away")
        need(x["blades"] == [bool(r <= 700) for r in f["rpm"][row]], "a propeller looks fast or slow against the log")
        need(x["marks"] == [bool(h <= 0.5) for h in f["motor"][row]], "a dead motor is marked against the log")
        need(x["chute"] == bool(f["chute"][row] > 0.01), "the parachute is open or closed against the log")
        need(x["balloon"] == [bool(f["t"][row] >= appears) for _ in about["obstacles"]], "the obstacle is there or not against the log")
        need(abs(x["fog"] - ((3 / f["visibility"][row] - 3 / 1000) / 4 + 1 / 12000)) < 1e-6, "the fog does not follow the log")
    # The camera, on every frame: never inside a building, and nothing between it and the drone
    eye = board.camera(shot)[0]
    for x in answer["frames"]:
        need(np.linalg.norm(eye[x["frame"]] - x["eye"]) < 0.002, "the camera is not where the storyboard puts it")
    if not shot.fixed:
        drone = f["p"][board.rows(shot)]
        for share in np.linspace(0, 1, 40):
            spots = eye + (drone - eye) * share
            for b in city["buildings"]:
                hit = inside(spots[:, :2], b["polygon"]) & (spots[:, 2] < b["height"])
                if hit.any():
                    x = {"frame": int(np.flatnonzero(hit)[0])}
                    need(False, f"building {b['id']} is {'around the camera' if share == 0 else 'in front of the drone'}")
    # The town: four rings of corners for every building of the map, and the same highest roof
    x = {"frame": "-"}
    need(answer["corners"] == 4 * sum(len(b["polygon"]) for b in city["buildings"]), "the town has other buildings than the map")
    need(abs(answer["highest"] - max(b["height"] for b in city["buildings"])) < 0.001, "the highest roof is not the map's")
    return bad, worst, len(answer["frames"])


def check_logs():
    bad = []
    for flight in sorted({s.flight for s in board.SHOTS}):
        _, _, about, now = raw(flight)
        if about["sha256"] != now:
            bad.append(f"runs/{flight} was changed after the flight")
    return bad


def check_video():
    note = VIDEO.with_suffix(".json")
    if not VIDEO.exists() or not note.exists():
        return [f"{VIDEO.relative_to(ROOT)} or its .json is missing. Run render.py and overlay.py"]
    bad, note = [], json.loads(note.read_text())
    s = json.loads(subprocess.run(["ffprobe", "-v", "error", "-count_packets", "-select_streams", "v", "-show_entries", "stream=width,height,r_frame_rate,nb_read_packets,pix_fmt,codec_name",
                                   "-of", "json", str(VIDEO)], capture_output=True, text=True, check=True).stdout)["streams"][0]
    want = {"width": 1920, "height": 1080, "r_frame_rate": f"{board.FPS}/1", "nb_read_packets": str(round(board.video_seconds() * board.FPS)), "pix_fmt": "yuv420p", "codec_name": "h264"}
    bad += [f"the video's {k} is {s[k]}, not {x}" for k, x in want.items() if s[k] != x]
    if hashlib.sha256(VIDEO.read_bytes()).hexdigest() != note["video_sha256"]:
        bad.append("the video is not the one that its .json describes")
    for flight, was in note["flights"].items():
        if raw(flight)[3] != was:
            bad.append(f"the video shows another {flight} flight than the log in runs/")
    for shot in board.SHOTS:
        if note["pictures"].get(shot.name) != render.fingerprint(shot, 1920, note["samples"]):
            bad.append(f"the {shot.name} shot was rendered from an older scene, map or log")
    return bad


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--scene", action="store_true", help="only the scene, not the finished video")
    a = p.parse_args()
    bad = check_logs()
    city = json.loads((ROOT / "maps/district.json").read_text())
    with tempfile.TemporaryDirectory() as folder, ThreadPoolExecutor(4) as pool:
        answers = pool.map(lambda s: ask_blender(s, folder), board.SHOTS)
        for shot, answer in zip(board.SHOTS, answers):
            wrong, worst, n = check_shot(shot, answer, city)
            bad += wrong
            print(f"{'OK  ' if not wrong else 'FAIL'} {shot.name:10} {n:3} frames compared, worst: " + ", ".join(f"{k} {v:.4f}" for k, v in worst.items()))
    if not a.scene:
        wrong = check_video()
        bad += wrong
        print("OK   the video matches the logs, the scene and the storyboard" if not wrong else "FAIL the video")
    for line in bad[:30]:
        print("  ", line)
    raise SystemExit(bool(bad))


if __name__ == "__main__":
    main()
