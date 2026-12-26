"""Renders the video in short blocks, so a stop costs one block and the disk never fills up.

    .venv/bin/python blender/render.py                    # all blocks that are still missing
    .venv/bin/python blender/render.py --shots motor,fog  # some shots

Each block becomes one small video in renders/work/ and its pictures are deleted. A block is made again only when its scene, flight log, map or settings changed.
"""
import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import storyboard as board  # noqa: E402

ROOT = HERE.parent
WORK = ROOT / "renders/work"
BLOCK = 125                   # frames: 5 s of video, about 250 MB of pictures
SAMPLES = 8                   # looks the same as 16 here: 0.05 of 255 apart on average


class Stopped(Exception):
    pass


@dataclass(frozen=True)
class Limits:
    disk_gb: float = 8.0      # always left free
    project_gb: float = 3.0   # this folder, environments included
    memory_gb: float = 6.0    # all Blenders together


@dataclass(frozen=True)
class Block:
    shot: board.Shot
    first: int
    last: int                 # not included


def blocks(shots):
    return [Block(s, k, min(k + BLOCK, s.frames)) for s in shots for k in range(0, s.frames, BLOCK)]


def blender():
    found = os.environ.get("BLENDER") or shutil.which("blender") or next(iter(sorted(map(str, Path.home().glob(".local/opt/blender-4.5*/blender")))), None)
    if not found:
        raise SystemExit("Blender 4.5 was not found. Unpack it anywhere and set BLENDER=/path/to/blender")
    return found


def fingerprint(shot, width, samples):
    """Changes whenever the pictures would change. The title is only in the overlay."""
    h = hashlib.sha256(repr((replace(shot, title=""), width, samples, board.log(shot.flight).manifest["sha256"])).encode())
    for path in ("blender/scene.py", "maps/district.json", "cad/meshes.npz"):
        h.update((ROOT / path).read_bytes())
    return h.hexdigest()[:12]


def file_of(block, work, width, samples):
    return Path(work) / f"{block.shot.name}-{block.first:04d}-{block.last:04d}-{fingerprint(block.shot, width, samples)}.mkv"


def free_bytes():
    return shutil.disk_usage(ROOT).free


def folder_bytes(folder):
    total = 0
    for base, _, names in os.walk(folder):
        for name in names:
            try:
                total += os.lstat(os.path.join(base, name)).st_size
            except FileNotFoundError:
                pass                                     # a picture that another block just deleted
    return total


def memory_bytes(pid):
    try:
        return int(next(line for line in Path(f"/proc/{pid}/status").read_text().splitlines() if line.startswith("VmRSS")).split()[1]) * 1024
    except (FileNotFoundError, ProcessLookupError, StopIteration):
        return 0


def count_frames(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-count_packets", "-select_streams", "v", "-show_entries", "stream=nb_read_packets", "-of", "csv=p=0", str(path)], capture_output=True, text=True)
    return int(out.stdout.strip().strip(",") or 0) if out.returncode == 0 else 0


class Watch:
    """Looks at disk and memory once a second, and stops every Blender when a limit is passed."""

    def __init__(self, limits, work):
        self.limits, self.work, self.running, self.why = limits, work, set(), None
        self.lock = threading.Lock()

    def look(self):
        if self.why:
            return self.why
        if free_bytes() < self.limits.disk_gb * 1e9:
            self.why = f"less than {self.limits.disk_gb:g} GB of disk is free"
        elif sum(memory_bytes(p.pid) for p in list(self.running)) > self.limits.memory_gb * 1e9:
            self.why = f"Blender takes more than {self.limits.memory_gb:g} GB of memory"
        return self.why

    def size(self):
        if folder_bytes(ROOT) > self.limits.project_gb * 1e9 or folder_bytes(self.work) > self.limits.project_gb * 1e9:
            self.why = self.why or f"the project folder is larger than {self.limits.project_gb:g} GB"
        return self.why

    def run(self, command, log):
        with open(log, "wb") as out:
            p = subprocess.Popen(command, stdout=out, stderr=subprocess.STDOUT)
        with self.lock:
            self.running.add(p)
        try:
            while True:
                try:
                    return p.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    if self.look():
                        raise Stopped(self.why) from None
        finally:
            if p.poll() is None:
                p.kill()
                p.wait()
            with self.lock:
                self.running.discard(p)


def make(block, target, watch, width, samples):
    if target.exists():
        return target
    if watch.look() or watch.size():
        raise Stopped(watch.why)
    pictures = target.with_suffix("")
    shutil.rmtree(pictures, ignore_errors=True)
    pictures.mkdir(parents=True)
    half = target.with_suffix(".part.mkv")
    began, want = time.monotonic(), block.last - block.first
    try:
        code = watch.run(["nice", "-n", "10", blender(), "-b", "--factory-startup", "--python-exit-code", "3", "--python", str(HERE / "scene.py"), "--", block.shot.name,
                          "--frames", f"{block.first}:{block.last}", "--out", str(pictures), "--width", str(width), "--samples", str(samples)], pictures / "blender.log")
        got = len(list(pictures.glob("*.png")))
        if code or got != want:
            tail = "\n".join((pictures / "blender.log").read_text(errors="replace").splitlines()[-8:])
            raise Stopped(f"{block.shot.name} {block.first}: Blender ended with {code} and {got} of {want} pictures\n{tail}")
        subprocess.run(["nice", "ffmpeg", "-y", "-v", "error", "-framerate", str(board.FPS), "-start_number", str(block.first), "-i", str(pictures / "%05d.png"),
                        "-c:v", "libx264", "-preset", "fast", "-crf", "10", "-pix_fmt", "yuv444p", str(half)], check=True)
        if count_frames(half) != want:
            raise Stopped(f"{block.shot.name} {block.first}: the encoded block has {count_frames(half)} of {want} frames")
        half.rename(target)
    finally:
        half.unlink(missing_ok=True)
        shutil.rmtree(pictures, ignore_errors=True)
    print(f"{time.strftime('%H:%M:%S')}  {target.name}  {want} frames in {time.monotonic() - began:.0f} s", flush=True)
    return target


def render(jobs, work=WORK, width=1920, samples=SAMPLES, side_by_side=3, limits=Limits()):
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    watch = Watch(limits, work)
    with ThreadPoolExecutor(side_by_side) as pool:
        futures = [pool.submit(make, b, file_of(b, work, width, samples), watch, width, samples) for b in jobs]
        problems = [f.exception() for f in futures if not f.cancelled() and f.exception()]
    if problems:
        raise problems[0]
    return [f.result() for f in futures]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--shots", help="names, separated by commas")
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--samples", type=int, default=SAMPLES)
    p.add_argument("--side-by-side", type=int, default=3)
    a = p.parse_args()
    names = a.shots.split(",") if a.shots else [s.name for s in board.SHOTS]
    jobs = blocks([s for s in board.SHOTS if s.name in names])
    began = time.monotonic()
    try:
        done = render(jobs, width=a.width, samples=a.samples, side_by_side=a.side_by_side)
    except Stopped as why:
        raise SystemExit(f"Stopped: {why}\nFinished blocks are kept. Run the same command again to go on.")
    print(f"{len(done)} blocks, {sum(b.last - b.first for b in jobs)} frames, {time.monotonic() - began:.0f} s")


if __name__ == "__main__":
    main()
