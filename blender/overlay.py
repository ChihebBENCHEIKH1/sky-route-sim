"""Puts the flight data on the rendered blocks and joins them into renders/sky-route-sim.mp4.

    .venv/bin/python blender/overlay.py                          # the whole video, after render.py
    .venv/bin/python blender/overlay.py --look motor:60 IN OUT   # one picture, to judge the layout

Everything written on a picture is read from the flight log: the same row that the 3D scene shows.
"""
import argparse
import hashlib
import json
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from math import atan2, cos, hypot, pi, sin
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import render  # noqa: E402
import storyboard as board  # noqa: E402

ROOT = HERE.parent
VIDEO = ROOT / "renders/sky-route-sim.mp4"
W, H, EDGE = 1920, 1080, 44
INK, SOFT, PANEL = (244, 247, 250), (160, 176, 192), (13, 20, 29, 205)
CALM, WARN, ALARM = (92, 200, 235), (247, 178, 60), (255, 92, 72)
STATE = {"PREFLIGHT": ("On the pad", CALM), "TAKEOFF": ("Taking off", CALM), "CRUISE": ("Flying the route", CALM), "SLOW": ("Flying slower", WARN), "AVOID": ("Going around", WARN),
         "HOLD": ("Holding still", WARN), "LANDING": ("Landing", CALM), "RTL": ("Flying home", WARN), "DIVERT": ("Going to a landing site", WARN), "LAND_NOW": ("Landing now", ALARM),
         "TERMINATE": ("Emergency descent", ALARM), "LANDED": ("On the ground", CALM)}
FULL_RPM = json.loads((ROOT / "config/octocopter.json").read_text())["max_rpm"]
FADE = 5                      # frames that get darker before a cut to another flight, and lighter after it


@lru_cache(None)
def font(weight, size):
    for name in (f"Lato-{weight}.ttf", "DejaVuSans-Bold.ttf" if weight in ("Bold", "Heavy") else "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def sharp(size, paint, scale=3):
    """Draws larger and shrinks, so round shapes have smooth edges."""
    big = Image.new("RGBA", (size[0] * scale, size[1] * scale), (0, 0, 0, 0))
    paint(ImageDraw.Draw(big), scale)
    return big.resize(size, Image.LANCZOS)


@lru_cache(None)
def panel(w, h, fill=PANEL, radius=14):
    return sharp((w, h), lambda d, s: d.rounded_rectangle((0, 0, w * s - 1, h * s - 1), radius * s, fill))


def paste(image, layer, at):
    image.paste(layer, at, layer)


# ---- What happened, in words ----

def story(flight):
    """[(second, colour, text)] for every logged event."""
    events, out, cause = board.log(flight).events, [], None
    for e in events:
        t, kind, what = e["t"], e["event"], e.get("what")
        if kind == "accepted":
            out.append((t, CALM, "Mission accepted: " + ", ".join(e["steps"])))
        elif kind == "injected":
            cause = t
            out.append((t, ALARM, {"wind": lambda: f"Wind rises to {hypot(*e['to']):.0f} m/s", "gust": lambda: f"A gust adds {hypot(*e['add']):.0f} m/s for {e['lasts_s']:g} s",
                                   "fog": lambda: f"Fog: sight falls to {e['range_m']:g} m", "obstacle": lambda: f"A balloon appears {e['ahead_m']:g} m ahead",
                                   "motor": lambda: "One motor stops", "power": lambda: "All motors lose power"}[what]()))
        elif kind == "detected":
            text = {"LOST": "Motor loss noticed", "WEAK": "Weak motor noticed", "UNCONTROLLABLE": "Too many motors lost to steer"}[e["health"]]
            out.append((t, WARN, f"{text}, {t - cause:.2f} s later"))
        elif kind == "parachute":
            out.append((t, WARN, f"Parachute released, {t - cause:.2f} s after the power loss"))
        elif kind == "state":
            words, colour = STATE[what]
            out.append((t, colour, f"{words}: {e['reason']}"))
    return out


# ---- Parts of the picture ----

def heading(image, shot):
    d = ImageDraw.Draw(image)
    about = board.log(shot.flight).manifest
    small = f"“{about['command']}”"
    wide = int(max(font("Bold", 46).getlength(shot.title), font("Regular", 25).getlength(small))) + 56
    paste(image, panel(wide, 118), (EDGE, EDGE))
    d.text((EDGE + 28, EDGE + 16), shot.title, INK, font("Bold", 46))
    d.text((EDGE + 28, EDGE + 74), small, SOFT, font("Regular", 25))
    if shot.speed not in (0, 1):
        text = f"{shot.speed:g}× speed"
        w = int(font("Bold", 25).getlength(text)) + 36
        paste(image, panel(w, 46), (EDGE + wide + 14, EDGE))
        d.text((EDGE + wide + 32, EDGE + 23), text, INK, font("Bold", 25), anchor="lm")


def state_chip(image, words, colour):
    w = int(font("Bold", 32).getlength(words)) + 84
    x = W - EDGE - w
    paste(image, panel(w, 64), (x, EDGE))
    paste(image, sharp((20, 20), lambda d, s: d.ellipse((0, 0, 20 * s - 1, 20 * s - 1), colour)), (x + 26, EDGE + 22))
    ImageDraw.Draw(image).text((x + 58, EDGE + 32), words, INK, font("Bold", 32), anchor="lm")


def happenings(image, shot, t):
    lines = [e for e in story(shot.flight) if shot.start - 3 <= e[0] <= t + 1e-6][-4:]
    y = EDGE + 136
    d = ImageDraw.Draw(image)
    for when, colour, text in lines:
        fresh = min(1.0, (t - when) / max(shot.speed, 1) / 0.25)
        w = int(font("Semibold", 26).getlength(text)) + 156
        paste(image, panel(w, 46, (*PANEL[:3], int(PANEL[3] * (0.4 + 0.6 * fresh)))), (EDGE, y))
        d.rectangle((EDGE, y + 9, EDGE + 5, y + 36), colour)
        d.text((EDGE + 110, y + 23), f"{when:.2f} s", SOFT, font("Regular", 24), anchor="rm", features=["tnum"])
        d.text((EDGE + 130, y + 23), text, INK, font("Semibold", 26), anchor="lm")
        y += 53


def numbers(image, f, row):
    sight, wind = float(f["visibility"][row]), f["wind"][row]
    cells = [("SPEED", f"{np.linalg.norm(f['v'][row]):.1f}", "m/s", INK), ("HEIGHT", f"{max(0.0, float(f['p'][row][2])):.0f}", "m", INK),
             ("SIGHT", "clear" if sight >= 999 else f"{sight:.0f}", "" if sight >= 999 else "m", WARN if sight < 30 else INK),
             ("BATTERY", f"{100 * float(f['battery'][row]):.0f}", "%", INK), ("WIND", f"{np.linalg.norm(wind):.0f}", "m/s", WARN if np.linalg.norm(wind) > 10 else INK)]
    each, high = 158, 112
    x, y = EDGE, H - EDGE - high
    paste(image, panel(each * 5 + 96, high), (x, y))
    d = ImageDraw.Draw(image)
    for i, (name, value, unit, colour) in enumerate(cells):
        left = x + 28 + i * each
        d.text((left, y + 17), name, SOFT, font("Bold", 19))
        d.text((left, y + 42), value, colour, font("Semibold", 44), features=["tnum"])
        d.text((left + font("Semibold", 44).getlength(value, features=["tnum"]) + 7, y + 62), unit, SOFT, font("Regular", 23))
    speed = float(np.linalg.norm(wind[:2]))

    def arrow(d, s):
        c, r = 37 * s, 35 * s
        d.ellipse((c - r, c - r, c + r, c + r), outline=(*SOFT, 150), width=2 * s)
        d.line((c, c - r, c, c - r + 9 * s), (*SOFT, 255), 3 * s)
        if speed > 0.5:
            a, long = atan2(wind[1], wind[0]), (10 + 16 * min(1, speed / 14)) * s
            dx, dy = cos(a), -sin(a)
            tip = (c + dx * long, c + dy * long)
            d.line((c - dx * long, c - dy * long, c + dx * (long - 6 * s), c + dy * (long - 6 * s)), WARN if speed > 10 else INK, 5 * s)
            d.polygon([tip] + [(tip[0] - 14 * s * cos(a + k), tip[1] + 14 * s * sin(a + k)) for k in (0.5, -0.5)], WARN if speed > 10 else INK)
    paste(image, sharp((74, 74), arrow), (x + each * 5 + 6, y + 19))


def motors(image, f, row, x, y, size):
    paste(image, panel(size, size), (x, y))
    rpm, health = f["rpm"][row], f["motor"][row]

    def paint(d, s):
        c, low, out, r = size * s / 2, size * s * 0.555, size * s * 0.30, size * s * 0.09
        for i in range(8):
            a = 2 * pi * (i + 0.5) / 8
            mx, my = c + out * sin(-a), low - out * cos(a)        # nose up, seen from above
            d.line((c, low, mx, my), (120, 134, 150), 3 * s)
            if health[i] <= 0.5:
                d.ellipse((mx - r, my - r, mx + r, my + r), (60, 16, 14), ALARM, 3 * s)
                k = r * 0.45
                d.line((mx - k, my - k, mx + k, my + k), ALARM, 4 * s)
                d.line((mx - k, my + k, mx + k, my - k), ALARM, 4 * s)
                continue
            share = float(rpm[i]) / FULL_RPM
            d.ellipse((mx - r, my - r, mx + r, my + r), (34, 48, 62))
            d.pieslice((mx - r, my - r, mx + r, my + r), -90, -90 + 360 * share, WARN if share > 0.92 else CALM)
            d.ellipse((mx - r * 0.55, my - r * 0.55, mx + r * 0.55, my + r * 0.55), (13, 20, 29))
        d.ellipse((c - 15 * s, low - 15 * s, c + 15 * s, low + 15 * s), (200, 208, 216))
        d.polygon([(c, low - 27 * s), (c - 7 * s, low - 13 * s), (c + 7 * s, low - 13 * s)], (200, 208, 216))
    paste(image, sharp((size, size), paint), (x, y))
    ImageDraw.Draw(image).text((x + 16, y + 10), "MOTORS", SOFT, font("Bold", 19))


HALF = 430                    # metres from the middle to the edge of the small map


@lru_cache(None)
def small_map(flight, size, s=2):
    """Buildings, the no-fly zone and the planned route, north up."""
    city, about = json.loads((ROOT / "maps/district.json").read_text()), board.log(flight).manifest
    image = Image.new("RGB", (size * s, size * s), (24, 36, 48))
    d = ImageDraw.Draw(image)

    def at(p):
        return ((p[0] + HALF) / (2 * HALF) * size * s, (HALF - p[1]) / (2 * HALF) * size * s)
    for b in city["buildings"]:
        d.polygon([at(p) for p in b["polygon"]], tuple(int(c * (0.75 + min(b["height"], 50) / 90)) for c in (74, 90, 106)))
    for z in city["no_fly"]:
        d.polygon([at(p) for p in z["polygon"]], (92, 36, 36), ALARM, 2)
    for leg in about["route"]:
        d.line([at(p) for p in leg], (150, 166, 182), 3)
    for p in city["places"].values():
        x, y = at((p["x"], p["y"]))
        d.ellipse((x - 6, y - 6, x + 6, y + 6), INK if p["kind"] == "pad" else (112, 176, 120))
    return image, at


def map_panel(image, shot, row, x, y, size):
    f, about = board.log(shot.flight).frames, board.log(shot.flight).manifest
    base, at = small_map(shot.flight, size)
    base = base.copy()
    d = ImageDraw.Draw(base)
    path = f["p"][: row + 1: 25, :2]
    if len(path) > 1:
        d.line([at(p) for p in path] + [at(f["p"][row])], CALM, 6, joint="curve")
    t = float(f["t"][row])
    for o in about["obstacles"]:
        if t >= next(e["t"] for e in board.log(shot.flight).events if e.get("what") == "obstacle"):
            ox, oy = at(np.mean(o["polygon"], axis=0))
            d.ellipse((ox - 9, oy - 9, ox + 9, oy + 9), WARN)
    px, py = at(f["p"][row])
    d.ellipse((px - 12, py - 12, px + 12, py + 12), INK, CALM, 4)
    base = base.resize((size, size), Image.LANCZOS)
    mask = panel(size, size, (0, 0, 0, 255)).getchannel("A")
    image.paste(base, (x, y), mask)
    ImageDraw.Draw(image).text((x + 16, y + 10), "MAP", INK, font("Bold", 19))


def footer(image, shot):
    about = board.log(shot.flight).manifest
    text = f"Simulation. Flight {about['scenario']}, seed {about['seed']}"
    if shot.name == "fog":
        text += ". Fog is drawn 4× thinner than logged, or you would not see the drone"
    d = ImageDraw.Draw(image)
    for dx, dy, colour in ((1, 1, (10, 16, 22)), (0, 0, INK)):
        d.text((EDGE + 4 + dx, H - 34 + dy), text, colour, font("Medium", 20))


def project(shot, k, points):
    """Where places on the map land in the picture. Blender's camera: 36 mm wide sensor."""
    eye, aim, lens = (x[k] for x in board.camera(shot))
    ahead = (aim - eye) / np.linalg.norm(aim - eye)
    right = np.cross(ahead, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, ahead)
    away = np.asarray(points, float) - eye
    deep = away @ ahead
    return np.stack([W / 2 + away @ right / deep * lens / 36 * W, H / 2 - away @ up / deep * lens / 36 * W], 1), deep


def places(image, shot, k):
    """The map shot: names on the island."""
    city, about = json.loads((ROOT / "maps/district.json").read_text()), board.log(shot.flight).manifest
    d = ImageDraw.Draw(image)
    named = [(n, (p["x"], p["y"], 0), INK) for n, p in city["places"].items() if p["kind"] == "pad"]
    zone = np.mean(city["no_fly"][0]["polygon"], axis=0)
    named.append(("No-fly zone", (*zone, 45), ALARM))
    spots, deep = project(shot, k, [p for _, p, _ in named])
    eye, taken, labels = board.camera(shot)[0][k], [], []
    for (name, at, colour), (x, y), far in zip(named, spots, deep):
        steep = (eye[2] - at[2]) / hypot(eye[0] - at[0], eye[1] - at[1])       # seen from low down, houses and trees hide a place
        if far < 1 or steep < 0.15 or not (120 < x < W - 120 and 240 < y < H - 170):
            continue
        w = int(font("Bold", 26).getlength(name)) + 32
        top = y - 100
        while any(abs(x - x2) < (w + w2) / 2 + 8 and abs(top - top2) < 50 for x2, top2, w2 in taken):
            top -= 10                                       # above a label that is already there
        taken.append((x, top, w))
        labels.append((name, colour, x, y))
    for (_, colour, x, y), (_, top, _) in zip(labels, taken):               # every line first, so none crosses a label
        d.line((x, y, x, top + 42), colour, 2)
    for (name, colour, x, _), (_, top, w) in zip(labels, taken):
        paste(image, panel(w, 44), (int(x - w / 2), int(top)))
        d.text((x, top + 22), name, colour, font("Bold", 26), anchor="mm")
    a = about["anchor"]
    lines = [f"{len(city['buildings'])} buildings from a GeoJSON file, now in metres around {a['lat']}° N {a['lon']}° E", "Bright line: the planned route, at least 8 m from every building that is too high to fly over"]
    wide = int(max(font("Regular", 26).getlength(x) for x in lines)) + 56
    paste(image, panel(wide, 100), (EDGE, H - EDGE - 100))
    for i, line in enumerate(lines):
        d.text((EDGE + 28, H - EDGE - 85 + 36 * i), line, INK if not i else SOFT, font("Regular", 26))


def draw(shot, k, image):
    f = board.log(shot.flight).frames
    row = int(board.rows(shot)[k])
    heading(image, shot)
    if shot.route:
        places(image, shot, k)
    else:
        state_chip(image, *STATE[board.log(shot.flight).manifest["states"][f["state"][row]]])
        happenings(image, shot, float(f["t"][row]))
        numbers(image, f, row)
        size = 250
        map_panel(image, shot, row, W - EDGE - size, H - EDGE - size, size)
        motors(image, f, row, W - EDGE - 2 * size - 14, H - EDGE - size, size)
    footer(image, shot)
    return image


def end_card(back):
    """The result of every flight in the video, from its manifest."""
    image = Image.blend(back.filter(ImageFilter.GaussianBlur(24)), Image.new("RGB", back.size, (10, 16, 24)), 0.80)
    d = ImageDraw.Draw(image)
    d.text((200, 130), "sky-route-sim", INK, font("Heavy", 84))
    d.text((204, 238), "A simulated delivery drone. Every picture you saw is one row of a recorded flight.", SOFT, font("Regular", 32))
    columns = [(204, "la"), (760, "la"), (1300, "ra"), (1716, "ra")]
    for (x, anchor), name in zip(columns, ("FLIGHT", "HOW IT ENDED", "FLIGHT TIME", "TOUCHDOWN SPEED")):
        d.text((x, 330), name, SOFT, font("Bold", 22), anchor=anchor)
    y, places = 376, json.loads((ROOT / "maps/district.json").read_text())["places"]
    for flight in dict.fromkeys(s.flight for s in board.SHOTS):
        about = board.log(flight).manifest
        r, start = about["result"], board.log(flight).frames["p"][0]
        home = min(places, key=lambda n: hypot(places[n]["x"] - start[0], places[n]["y"] - start[1]))
        end = "Under the parachute" if r["chute_open"] else f"{'Back at' if r['landed_at'] == home else 'At'} {r['landed_at']}"
        d.line((204, y, 1716, y), (52, 66, 80), 2)
        for (x, anchor), text, weight in zip(columns, (about["title"], end, f"{r['seconds']:.0f} s", f"{r['touchdown_ms']:.1f} m/s"), ("Bold", "Regular", "Regular", "Regular")):
            d.text((x, y + 20), text, INK, font(weight, 36), anchor=anchor, features=["tnum"])
        y += 84
    d.text((204, y + 34), "Simulated only. No real drone was built or flown.", SOFT, font("Regular", 28))
    return image


# ---- The video ----

ENCODE = ["-c:v", "libx264", "-preset", "slow", "-crf", "21", "-pix_fmt", "yuv420p", "-g", "50", "-video_track_timescale", "12800"]


def segment(name):
    """One shot with its overlays, or the end card."""
    out = render.WORK / f"final-{name}.mp4"
    names = [s.name for s in board.SHOTS]
    write = subprocess.Popen(["nice", "ffmpeg", "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(board.FPS), "-i", "-", *ENCODE, str(out)], stdin=subprocess.PIPE)
    if name == "end":
        last = render.file_of(render.blocks([board.SHOTS[-1]])[-1], render.WORK, W, render.SAMPLES)
        shot = board.SHOTS[-1]
        for back in decode(last):
            pass
        card, n = np.asarray(end_card(back)).astype(float), board.END_CARD_S * board.FPS
        for k in range(n):
            write.stdin.write((card * min(1, (k + 1) / (2 * FADE), (n - k) / (2 * FADE))).astype("u1").tobytes())
    else:
        shot, k = board.SHOTS[names.index(name)], 0
        before = names.index(name) == 0 or board.SHOTS[names.index(name) - 1].flight != shot.flight
        after = names.index(name) == len(names) - 1 or board.SHOTS[names.index(name) + 1].flight != shot.flight
        for block in render.blocks([shot]):
            for image in decode(render.file_of(block, render.WORK, W, render.SAMPLES)):
                draw(shot, k, image)
                light = min(1, (k + 1) / FADE if before else 1, (shot.frames - k) / FADE if after else 1)
                data = image.tobytes() if light == 1 else (np.asarray(image) * light).astype("u1").tobytes()
                write.stdin.write(data)
                k += 1
        if k != shot.frames:
            raise SystemExit(f"{name}: {k} of {shot.frames} frames. Run render.py again")
    write.stdin.close()
    if write.wait():
        raise SystemExit(f"{name}: ffmpeg failed")
    return out


def decode(path):
    if not path.exists():
        raise SystemExit(f"{path.name} is missing. Run render.py first")
    read = subprocess.Popen(["ffmpeg", "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
    while len(data := read.stdout.read(W * H * 3)) == W * H * 3:
        yield Image.frombytes("RGB", (W, H), data)
    read.wait()


def video():
    names = [s.name for s in board.SHOTS] + ["end"]
    with ProcessPoolExecutor(5) as pool:
        parts = list(pool.map(segment, names))
    listing = render.WORK / "final.txt"
    listing.write_text("".join(f"file '{p}'\n" for p in parts))
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", str(listing), "-c", "copy", "-movflags", "+faststart", str(VIDEO)], check=True)
    for p in parts:
        p.unlink()
    note = {"video_sha256": hashlib.sha256(VIDEO.read_bytes()).hexdigest(), "samples": render.SAMPLES, "seconds": board.video_seconds(),
            "flights": {s.flight: board.log(s.flight).manifest["sha256"] for s in board.SHOTS}, "pictures": {s.name: render.fingerprint(s, W, render.SAMPLES) for s in board.SHOTS}}
    VIDEO.with_suffix(".json").write_text(json.dumps(note, indent=1) + "\n")
    print(f"{VIDEO.relative_to(ROOT)}: {board.video_seconds():g} s, {VIDEO.stat().st_size / 1e6:.0f} MB")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--look", nargs=3, metavar=("SHOT:FRAME", "IN", "OUT"))
    a = p.parse_args()
    if not a.look:
        return video()
    name, k = a.look[0].split(":")
    image = Image.open(a.look[1]).convert("RGB").resize((W, H), Image.LANCZOS)
    if name == "end":
        end_card(image).save(a.look[2])
    else:
        draw(next(s for s in board.SHOTS if s.name == name), int(k), image).save(a.look[2])


if __name__ == "__main__":
    main()
