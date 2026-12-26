"""The renderer's promises, tested with a stand-in for Blender: resume, exact frame counts, and the disk and memory limits."""
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "blender"))
import render  # noqa: E402

pytestmark = pytest.mark.skipif(not shutil.which("ffmpeg"), reason="ffmpeg is not installed")

FAKE = """#!{python}
import sys, time
from pathlib import Path
from PIL import Image
a = sys.argv[sys.argv.index("--") + 1:]
first, last = map(int, a[a.index("--frames") + 1].split(":"))
out = Path(a[a.index("--out") + 1])
with open("{calls}", "a") as f: f.write(f"{{a[0]}} {{first}}:{{last}}\\n")
mode = Path("{mode}").read_text()
if mode == "greedy": hog = bytearray(300_000_000); time.sleep(20)
if mode == "slow": time.sleep(20)
for k in range(first, last - (mode == "one short")):
    Image.new("RGB", (64, 36), (k % 256, 0, 0)).save(out / f"{{k:05d}}.png")
sys.exit(3 if mode == "crash" else 0)
"""


@pytest.fixture
def studio(tmp_path, monkeypatch):
    calls, mode, fake = tmp_path / "calls", tmp_path / "mode", tmp_path / "blender"
    calls.write_text(""), mode.write_text("")
    fake.write_text(FAKE.format(python=sys.executable, calls=calls, mode=mode))
    fake.chmod(0o755)
    monkeypatch.setenv("BLENDER", str(fake))
    monkeypatch.setattr(render, "fingerprint", lambda shot, width, samples: f"{shot.name}{width}{samples}")
    work = tmp_path / "work"
    jobs = [render.Block(shot, first, last) for shot, first, last in ((render.board.SHOTS[0], 0, 6), (render.board.SHOTS[0], 6, 10), (render.board.SHOTS[1], 0, 5))]

    def go(**limits):
        return render.render(jobs, work, width=64, samples=1, side_by_side=2, limits=render.Limits(**limits))
    go.calls, go.mode, go.work = (lambda: sorted(calls.read_text().split("\n")[:-1])), mode.write_text, work
    return go


def frames(path):
    return int(subprocess.run(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v", "-show_entries", "stream=nb_read_frames", "-of", "csv=p=0", path],
                              capture_output=True, text=True, check=True).stdout)


def test_every_block_has_its_frames_and_no_pictures_are_left(studio):
    done = studio()
    assert [frames(p) for p in done] == [6, 4, 5]
    assert not list(studio.work.rglob("*.png"))


def test_a_second_run_renders_nothing_again(studio):
    studio()
    first = studio.calls()
    studio()
    assert studio.calls() == first


def test_after_a_crash_only_the_missing_block_is_rendered(studio):
    done = studio()
    done[1].unlink()
    (studio.work / "half").mkdir()
    before = len(studio.calls())
    studio()
    assert studio.calls()[-1] and len(studio.calls()) == before + 1


def test_other_settings_are_rendered_again(studio, monkeypatch):
    studio()
    monkeypatch.setattr(render, "fingerprint", lambda *a: "changed")
    studio()
    assert len(studio.calls()) == 6


@pytest.mark.parametrize("mode", ["one short", "crash"])
def test_a_bad_block_is_not_kept(studio, mode):
    studio.mode(mode)
    with pytest.raises(render.Stopped):
        studio()
    assert not list(studio.work.rglob("*.mkv"))
    studio.mode("")
    assert [frames(p) for p in studio()] == [6, 4, 5]


def test_it_stops_before_starting_when_the_disk_is_nearly_full(studio):
    with pytest.raises(render.Stopped, match="disk"):
        studio(disk_gb=10**6)
    assert studio.calls() == []


def test_it_stops_a_render_when_the_disk_fills_up_meanwhile(studio, monkeypatch):
    studio.mode("slow")
    free = iter([50e9] * 4)
    monkeypatch.setattr(render, "free_bytes", lambda: next(free, 1e9))
    with pytest.raises(render.Stopped, match="disk"):
        studio()


def test_it_stops_a_blender_that_takes_too_much_memory(studio):
    studio.mode("greedy")
    with pytest.raises(render.Stopped, match="memory"):
        studio(memory_gb=0.2)


def test_it_stops_when_the_project_grows_too_big(studio):
    with pytest.raises(render.Stopped, match="project"):
        studio(project_gb=0)


def test_blocks_cover_every_frame_once():
    seen = {}
    for b in render.blocks(render.board.SHOTS):
        assert 0 < b.last - b.first <= render.BLOCK
        seen.setdefault(b.shot.name, []).extend(range(b.first, b.last))
    assert seen == {s.name: list(range(s.frames)) for s in render.board.SHOTS}
