"""Flies the built page in a real Chrome. It needs Google Chrome and a build:

    python web/build.py && python -m pytest web/test_page.py -n 4
"""
import functools
import http.server
import threading
from pathlib import Path

import pytest
from playwright.sync_api import sync_playwright

from sky_route_sim.live import Live

DIST = Path(__file__).resolve().parent / "dist"
A_TO_B = "fly from Harbor Pad to Hilltop Clinic, avoid obstacles"
SOFTWARE_3D = ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]       # a test machine has no graphics card
PHONE = {"viewport": {"width": 390, "height": 844}, "is_mobile": True, "has_touch": True}


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *_):
        pass


@pytest.fixture(scope="session")
def site():
    assert (DIST / "index.html").exists(), "run python web/build.py first"
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=DIST))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{server.server_address[1]}/"
    server.shutdown()


@pytest.fixture(scope="session")
def launch():
    with sync_playwright() as p:
        yield functools.partial(p.chromium.launch, channel="chrome")


@pytest.fixture(scope="session")
def window(launch):
    """One browser window for each screen size. Tests share its cache, so Python is downloaded once."""
    browser, windows = launch(args=SOFTWARE_3D), {}

    def window(**screen):
        key = str(screen)
        if key not in windows:
            windows[key] = browser.new_context(**({"viewport": {"width": 1000, "height": 700}} | screen))
        return windows[key]

    yield window
    browser.close()


@pytest.fixture
def visit(window, site):
    """Opens the page. Every test also fails on any error in the browser's console."""
    errors, pages = [], []

    def visit(address="?seed=1", **screen):
        page = window(**screen).new_page()
        pages.append(page)
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(site + address)
        return page

    yield visit
    for page in pages:
        page.close()
    assert not errors


def until(page, *states, seconds=120):
    page.wait_for_function("want => want.includes(document.getElementById('state').dataset.state)", arg=states, timeout=seconds * 1000)


def cruise(page):
    page.click("[data-speed='6']")
    until(page, "CRUISE")


def log(page):
    return page.evaluate("[...document.querySelectorAll('#log li')].map(e => e.lastChild.textContent)")


def contrast(page, selector):
    """Text against everything painted behind it, over a white or a black picture, whichever is worse. WCAG asks for 4.5."""
    return page.evaluate("""selector => {
        const parts = c => { const n = c.match(/[\\d.]+/g).map(Number); return n.length < 4 ? [...n, 1] : n; };
        const light = rgb => rgb.map(v => v / 255).map(v => v <= .04045 ? v / 12.92 : ((v + .055) / 1.055) ** 2.4).reduce((s, v, i) => s + v * [.2126, .7152, .0722][i], 0);
        const layers = [];
        for (let e = document.querySelector(selector); e !== document.body; e = e.parentElement) layers.unshift(parts(getComputedStyle(e).backgroundColor));
        const text = light(parts(getComputedStyle(document.querySelector(selector)).color).slice(0, 3));
        return Math.min(...[0, 255].map(picture => {
            const behind = light(layers.reduce((under, [r, g, b, a]) => [r, g, b].map((v, i) => v * a + under[i] * (1 - a)), [picture, picture, picture]));
            return (Math.max(text, behind) + .05) / (Math.min(text, behind) + .05);
        }));
    }""", selector)


def test_the_browser_flies_the_same_flight_as_python(visit):
    motor = {"type": "motor", "motor": 2, "thrust": 0}
    there = visit("?seed=1").evaluate("""([command, fault]) => new Promise((done, failed) => {
        const worker = new Worker("worker.js", { type: "module" }), answers = [];
        worker.onmessage = ({ data }) => {
            if (data.failed) failed(new Error(data.failed));
            if (data.ready) for (const m of [{ start: { command, seed: 1 } }, { flight: 1, until: 60 }, { fault }, { flight: 1, until: 400 }]) worker.postMessage(m);
            if (data.flight && answers.push(data) === 2) done({ result: data.result, numbers: answers.flatMap(a => [...a.rows]) });
        };
    })""", [A_TO_B, motor])
    here = Live(A_TO_B, 1)
    numbers = list(here.advance_json(60)[0])
    here.disturb(motor)
    numbers += here.advance_json(400)[0]
    assert there["result"]["end_state"] == "LANDED"
    assert len(there["numbers"]) == len(numbers)
    assert there["numbers"] == pytest.approx(numbers, rel=1e-4, abs=1e-4)


def test_a_stopped_motor_ends_at_a_landing_site(visit):
    page = visit()
    cruise(page)
    page.click(".motor >> nth=2")
    until(page, "DIVERT")
    assert "Motor 3 stopped" in log(page)
    until(page, "OVER")
    assert page.inner_text("#doing").startswith("Landed at ")
    assert "It notices: motor 3 is dead" in log(page)


def test_all_motors_stopped_ends_under_the_parachute(visit):
    page = visit()
    cruise(page)
    page.click("text=Stop all eight")
    until(page, "TERMINATE")
    until(page, "OVER")
    assert page.inner_text("#doing") == "Down under the parachute"
    assert "It notices: it cannot be steered any more" in log(page)


def test_an_unknown_place_is_refused_and_the_next_command_flies(visit):
    page = visit()
    until(page, "TAKEOFF")
    page.fill("#command", "fly to Atlantis")
    page.press("#command", "Enter")
    until(page, "OVER")
    assert page.inner_text("#doing") == "It stays on the ground"
    page.fill("#command", "go to East Lawn, then return home")
    page.click("#go")
    until(page, "TAKEOFF")


def test_the_video_link_starts_the_video(visit):
    page = visit("?seed=1#video")
    page.wait_for_function("document.querySelector('video').currentTime > 0.5", timeout=20_000)
    page.keyboard.press("Escape")
    page.wait_for_function("!document.getElementById('film').open && document.querySelector('video').paused")


def test_a_pressed_button_can_be_read_under_the_mouse(visit):
    page = visit()
    until(page, "TAKEOFF")
    page.click("[data-fog]")
    page.click("[data-wind]")
    page.click("[data-speed='1']")
    for button in ("[data-fog]", "[data-wind]", "[data-speed='1']", "[data-camera=follow]"):
        page.hover(button)
        assert contrast(page, button) > 4.5, button


def test_the_note_can_be_read_over_the_city(visit):
    assert contrast(visit(), ".note") > 4.5


def test_without_3d_it_says_so_and_still_flies(launch, site):
    with launch(args=["--disable-3d-apis"]) as browser:
        page = browser.new_page()
        page.goto(site + "?seed=1")
        cruise(page)
        assert "cannot show 3D" in page.inner_text("#view")


def test_every_library_file_for_3d_has_a_checksum(visit):
    page = visit()
    until(page, "TAKEOFF")
    loaded = page.evaluate("performance.getEntriesByType('resource').map(r => r.name).filter(n => n.includes('/npm/three@'))")
    listed = page.evaluate("Object.keys(JSON.parse(document.querySelector('script[type=importmap]').textContent).integrity)")
    assert sorted(loaded) == sorted(listed)


def test_a_phone_shows_what_the_page_is_and_keeps_the_flight_in_view(visit):
    page = visit(**PHONE)
    until(page, "TAKEOFF")
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    for part in ("#doing", "h1", "header p"):
        box = page.locator(part).bounding_box()
        assert box["y"] >= 0 and box["y"] + box["height"] <= 844, part
    page.locator("text=Freeze the planner").scroll_into_view_if_needed()
    page.wait_for_timeout(300)
    box = page.locator("#doing").bounding_box()
    assert 0 <= box["y"] <= 844 / 2
