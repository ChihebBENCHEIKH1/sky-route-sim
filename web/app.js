// The clock, the words and the buttons. Everything shown about the flight comes from the log rows of the Python simulator.
import { Scene } from "./scene.js";

const $ = id => document.getElementById(id);
const WORDS = {
  PREFLIGHT: ["On the pad", "calm"], TAKEOFF: ["Taking off", "calm"], CRUISE: ["Flying the route", "calm"], SLOW: ["Flying slower", "warn"],
  AVOID: ["Going around", "warn"], HOLD: ["Holding still", "warn"], LANDING: ["Landing", "calm"], RTL: ["Flying home", "warn"],
  DIVERT: ["Going to a landing site", "warn"], LAND_NOW: ["Landing right here", "alarm"], TERMINATE: ["Motors off, parachute", "alarm"], LANDED: ["On the ground", "calm"],
};
const WHY = { "mission accepted": "The command makes sense and the route is safe", "way is clear": "The way is clear", "no mission": "Reading the command", landed: "Landed" };
const AHEAD_S = 0.12;                      // how far Python may be ahead of the picture: short, so a click counts at once
const HOME = [-352, -262], FULL_RPM = 8500;
const SEED = Number(new URLSearchParams(location.search).get("seed"));   // ?seed=7 repeats the sensor noise of one flight

const worker = new Worker("worker.js", { type: "module" });
let scene = null, about = null, rows = [], news = [], width = 0, at = {};
let flight = 0, playing = false, busy = false, over = null, now = 0, speed = 2, last = 0, stopped = new Set(), reason = "", foggy = false, windy = false, failed = false;

// ---- The eight motors, seen from above, nose up

const SVG = "http://www.w3.org/2000/svg";
function draw(parent, name, attributes, text) {
  const e = document.createElementNS(SVG, name);
  for (const [k, v] of Object.entries(attributes)) e.setAttribute(k, v);
  if (text !== undefined) e.textContent = text;
  parent.append(e);
  return e;
}
const RING = 25, AROUND = 2 * Math.PI * RING;
const motors = Array.from({ length: 8 }, (_, i) => {
  const a = Math.PI / 4 * (i + 0.5), x = -84 * Math.sin(a), y = -84 * Math.cos(a);       // the drone's x points up here, its y to the left
  draw($("motors"), "line", { x1: 0, y1: 0, x2: x * 0.68, y2: y * 0.68, class: "frame" });
  const g = draw($("motors"), "g", { class: "motor", transform: `translate(${x.toFixed(2)} ${y.toFixed(2)})`, role: "button", tabindex: 0, "aria-label": `Stop motor ${i + 1}` });
  draw(g, "circle", { r: 30, class: "plate" });
  const rpm = draw(g, "circle", { r: RING, class: "rpm", transform: "rotate(-90)", "stroke-dasharray": `0 ${AROUND}` });
  draw(g, "text", {}, i + 1);
  const stop = () => { if (playing && !stopped.has(i)) disturb({ type: "motor", motor: i, thrust: 0 }); };
  g.addEventListener("click", stop);
  g.addEventListener("keydown", e => { if (e.key === "Enter" || e.key === " ") { e.preventDefault(); stop(); } });
  return { g, rpm };
});
draw($("motors"), "circle", { r: 24, class: "body" });
draw($("motors"), "path", { d: "M0 -18 L6 -8 L-6 -8 Z", class: "nose" });

// ---- Flying

function fly() {
  const command = $("command").value.trim();
  if (!about || !command) return;
  flight++;
  rows = []; news = []; now = 0; over = null; busy = false; reason = ""; stopped = new Set(); foggy = windy = false; playing = true;
  $("log").replaceChildren();
  $("again").hidden = true;
  for (const b of document.querySelectorAll(".break button")) { b.disabled = false; if (b.hasAttribute("aria-pressed")) b.setAttribute("aria-pressed", "false"); }
  for (const m of motors) { m.g.classList.remove("dead"); m.g.setAttribute("aria-disabled", "false"); }
  scene?.reset();
  worker.postMessage({ start: { command, seed: SEED || 1 + Math.floor(Math.random() * 1e6) } });
  ask(0.1);
}

function ask(until) {
  busy = true;
  worker.postMessage({ flight, until });
}

function disturb(fault) {
  if (!playing) return;
  worker.postMessage({ fault });
  for (const i of fault.type === "power" ? motors.keys() : fault.type === "motor" ? [fault.motor] : []) {
    stopped.add(i);
    motors[i].g.classList.add("dead");
    motors[i].g.setAttribute("aria-disabled", "true");
  }
}

worker.onmessage = ({ data }) => {
  if (data.failed) return fail(data.failed);
  if (data.loading) { $("doing").textContent = data.loading; return; }
  if (data.ready) {
    about = data.ready;
    width = about.columns.length;
    about.columns.forEach((name, i) => { at[name] = i; });
    $("go").disabled = false;
    fly();
    return;
  }
  if (data.flight !== flight) return;       // an answer about a flight that was replaced
  busy = false;
  for (let i = 0; i < data.rows.length; i += width) rows.push(data.rows.subarray(i, i + width));
  news.push(...data.news);
  reason = data.reason;
  if (data.route.length) scene?.route(data.route);
  scene?.seen(data.seen);
  if (data.over) over = data;
};
worker.onerror = e => fail(e.message || "the Python part did not load");

function fail(message) {
  console.error(message);
  failed = true; playing = false;
  $("state").dataset.mood = "alarm";
  $("doing").textContent = "The simulator did not start";
  $("why").textContent = "Your browser may be too old or offline. The video still works.";
  for (const b of document.querySelectorAll(".break button, #go")) b.disabled = true;
}

// ---- Words

const clock = t => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
const sentence = s => (s = WHY[s] || s) && s[0].toUpperCase() + s.slice(1);

const dead = lost => {
  const names = lost.map(i => i + 1), end = names.pop();
  return names.length ? `motors ${names.join(", ")} and ${end} are dead` : `motor ${end} is dead`;
};

function tell(e) {
  const what = {
    state: () => WORDS[e.what][0], accepted: () => null, refused: () => "Command refused", crash: () => null, parachute: () => "Parachute out",
    detected: () => e.health === "OK" ? null : `It notices: ${e.health === "UNCONTROLLABLE" ? "it cannot be steered any more" : e.lost.length ? dead(e.lost) : "a motor is weak"}`,
    injected: () => ({ motor: `Motor ${e.motor + 1} stopped`, power: "All motors stopped", gust: "Gust", wind: "Wind turns", obstacle: "Balloon in the way", position: "Position lost",
      scan: "Obstacle sensor off", planner: "Planner frozen", fog: e.range_m > 100 ? "Fog lifts" : "Fog comes in" })[e.what],
  }[e.event]?.();
  if (e.event === "injected" && e.what === "obstacle") scene?.balloon(e);
  if (!what) return;
  const li = document.createElement("li");
  li.append(Object.assign(document.createElement("span"), { textContent: clock(e.t) }), what);
  if (e.event === "state") {                // the state of now stands below in large letters: it joins the list when it ends
    $("log").querySelector(".now")?.classList.remove("now");
    li.className = "now";
  }
  $("log").append(li);
  while ($("log").children.length > 5) $("log").firstChild.remove();
}

function ending({ result: r, refusal }) {
  if (refusal) return ["It stays on the ground", sentence(refusal.replace(/^cannot plan: /, "")) + ".", "warn"];
  const speed = r.touchdown_ms.toFixed(1), near = r.landing_error_m, place = r.landed_at;
  if (r.crash) return [r.crash.into === "wall" ? "It hit a building" : "It hit the balloon",
    `At ${r.crash.speed.toFixed(1)} m/s. The simulation stops here, because it cannot calculate what a crash does.`, "alarm"];
  if (r.end_state !== "LANDED") return ["Still in the air", "Seven minutes is as long as this simulation flies.", "warn"];
  const where = near < 6 ? `${near.toFixed(1)} m from the centre of ${place}` : r.on_roof ? `on a roof, ${near.toFixed(0)} m from ${place}` : `${near.toFixed(0)} m from ${place}`;
  if (r.touchdown_ms <= 1.5) return [near < 6 ? `Landed at ${place}` : "Landed", `${near < 6 ? near.toFixed(1) + " m from the centre" : sentence(where)}, at ${speed} m/s.`, "calm"];
  if (r.chute_open > 0.9) return ["Down under the parachute", `${sentence(where)}. It hit the ground at ${speed} m/s, wherever the wind took it.`, "warn"];
  return ["It fell", `It hit the ground at ${speed} m/s. It was too low for the parachute.`, "alarm"];
}

function show(row) {
  const get = name => row[at[name]], state = about.states[get("state")], [doing, mood] = WORDS[state];
  $("doing").textContent = doing;
  $("why").textContent = sentence(reason);
  $("state").dataset.mood = mood;
  $("state").dataset.state = state;
  $("speed").textContent = Math.hypot(get("vx"), get("vy"), get("vz")).toFixed(1);
  $("height").textContent = Math.max(0, get("height") - 0.2).toFixed(0);
  $("wind").textContent = Math.hypot(get("windx"), get("windy")).toFixed(0);
  $("sight").textContent = get("visibility") > 100 ? "clear" : `${get("visibility").toFixed(0)} m`;
  $("battery").textContent = (get("battery") * 100).toFixed(0);
  motors.forEach((m, i) => m.rpm.setAttribute("stroke-dasharray", `${(AROUND * Math.min(1, get("rpm" + i) / FULL_RPM)).toFixed(1)} ${AROUND}`));
}

// ---- One picture. Between two log rows, 0.02 s apart, positions are blended

function pose(t) {
  let i = rows.length - 1;
  while (i > 0 && rows[i - 1][0] >= t) i--;
  if (i > 200) { rows.splice(0, i - 100); i = 100; }
  const b = rows[i], a = rows[Math.max(0, i - 1)], span = b[0] - a[0], k = span > 0 ? Math.min(1, Math.max(0, (t - a[0]) / span)) : 1;
  return { a, b, k, at };
}

let shown = 0;
function frame(time) {
  requestAnimationFrame(frame);
  const dt = Math.min(0.1, (time - last) / 1000);
  last = time;
  if (playing && rows.length) {
    const end = rows[rows.length - 1][0];
    now = Math.min(end, now + dt * speed);
    if (!busy && !over && now + AHEAD_S * speed > end) ask(now + (AHEAD_S + 0.1) * speed);
    while (news.length && news[0].t <= now + 0.02) tell(news.shift());
    const p = pose(now);
    if (time - shown > 90) { show(p.b); shown = time; }
    scene?.pose(p, dt * speed);
    if (over && now >= end) finish();
  }
  scene?.render(dt);
}

function finish() {
  playing = false;
  while (news.length) tell(news.shift());
  $("log").querySelector(".now")?.classList.remove("now");
  show(rows[rows.length - 1]);
  const [doing, why, mood] = ending(over);
  $("doing").textContent = doing;
  $("why").textContent = why;
  $("state").dataset.mood = mood;
  $("state").dataset.state = "OVER";
  $("again").hidden = false;
  for (const b of document.querySelectorAll(".break button")) b.disabled = true;
  for (const m of motors) m.g.setAttribute("aria-disabled", "true");
}

// ---- Buttons

const press = (group, button) => { for (const b of document.querySelectorAll(`[${group}]`)) b.setAttribute("aria-pressed", String(b === button)); };
for (const b of document.querySelectorAll("[data-fault]")) b.addEventListener("click", () => {
  disturb(JSON.parse(b.dataset.fault));
  b.disabled = true;
});
// The wind comes from the side of the way to Hilltop Clinic, as in the recorded flights.
document.querySelector("[data-gust]").addEventListener("click", () => disturb({ type: "gust", add: [7.1, -7.1], lasts_s: 7 }));
document.querySelector("[data-wind]").addEventListener("click", e => {
  windy = !windy;
  disturb({ type: "wind", to: windy ? [5.7, -5.7] : [-5.7, 5.7], ramp_s: 4 });          // winds add up, so the opposite one ends it
  e.currentTarget.setAttribute("aria-pressed", String(windy));
});
document.querySelector("[data-fog]").addEventListener("click", e => {
  foggy = !foggy;
  disturb({ type: "fog", range_m: foggy ? 6 : 1000, ramp_s: 6 });
  e.currentTarget.setAttribute("aria-pressed", String(foggy));
});
for (const b of document.querySelectorAll("[data-ahead]")) b.addEventListener("click", () => disturb({ type: "obstacle", ahead_m: Number(b.dataset.ahead), radius_m: 4, aside_m: 0.5 }));
for (const b of document.querySelectorAll("[data-speed]")) b.addEventListener("click", () => { speed = Number(b.dataset.speed); press("data-speed", b); });
for (const b of document.querySelectorAll("[data-camera]")) b.addEventListener("click", () => { scene?.look(b.dataset.camera); press("data-camera", b); });
$("fly").addEventListener("submit", e => { e.preventDefault(); fly(); });
$("again").addEventListener("click", fly);

const film = $("film"), video = film.querySelector("video");
const watch = () => { film.showModal(); video.play().catch(() => {}); };       // a browser that refuses to start it still shows the play button
$("watch").addEventListener("click", watch);
$("close").addEventListener("click", () => film.close());
film.addEventListener("click", e => { if (e.target === film) film.close(); });
film.addEventListener("close", () => { video.pause(); if (location.hash === "#video") history.replaceState(null, "", location.pathname); });
if (location.hash === "#video") watch();
addEventListener("hashchange", () => { if (location.hash === "#video" && !film.open) watch(); });

for (const b of document.querySelectorAll(".break button")) b.disabled = true;
try {
  scene = await Scene.create($("canvas"), HOME);
} catch (e) {
  console.error(e);                        // the flight, its readings and the video also work without 3D
  $("view").append(Object.assign(document.createElement("p"), { textContent: "This browser cannot show 3D here. The flight goes on, and so does the video." }));
}
requestAnimationFrame(frame);
