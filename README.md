# Sky Route Sim

[![Tests](https://github.com/ChihebBENCHEIKH1/sky-route-sim/actions/workflows/tests.yml/badge.svg)](https://github.com/ChihebBENCHEIKH1/sky-route-sim/actions/workflows/tests.yml)

**A simulated delivery drone that flies from A to B over a mapped district, and lands safely when wind, fog, surprise obstacles or dead motors get in the way.**

**[Fly it in your browser](https://chihebbencheikh1.github.io/sky-route-sim/)**: stop a motor, let fog in, drop a balloon in its way, and see how it lands.

[![One motor stops in flight, and the drone lands in the park](renders/motor.gif)](https://chihebbencheikh1.github.io/sky-route-sim/)

[Watch the video](https://chihebbencheikh1.github.io/sky-route-sim/#video) (80 seconds, no sound). Every picture in it shows one line of a recorded flight.

This is a **simulation**. No drone has been built or flown. The island is made up, and commands are read by fixed patterns, not by a language model.

## How it works

1. A GeoJSON map becomes local metres, after checks on its coordinates, heights and size.
2. You type "fly from Harbor Pad to Hilltop Clinic, avoid obstacles". The planner turns it into a route. A validator refuses any point that is not on the map or was not in your sentence.
3. A safety layer decides 50 times a second: go on, slow down, avoid, wait, go home, land now or open the parachute. It sees only what its sensors measure.
4. An adapter turns that decision into eight motor speeds. It is the only part that knows this is a drone.
5. A fault injector adds wind, fog, obstacles and broken motors at fixed moments, the same ones every time.
6. Blender replays the flight log. It never adds a movement of its own.

The planner can be late, wrong or frozen. It has no way to reach a motor.

The [website](https://chihebbencheikh1.github.io/sky-route-sim/) runs these same Python files in your browser, with [Pyodide](https://pyodide.org). JavaScript only draws the flight and passes on your clicks. On every change, Chrome flies one flight that must match the same flight outside the browser.

## Why eight motors

| After one motor stops | Lift left while level | Turning strength left |
|---|---|---|
| 4 motors | 0.00 x weight | 0 % |
| 6 motors | 1.33 x weight | 0 % |
| **8 motors** | **1.41 x weight** | **41 %** |

Six motors can still carry the drone, but cannot correct it in one direction. When two of the eight fail, only 8 of 28 pairs can still be steered. For the rest there is a parachute.

## What happens when things go wrong

| Flight | What the drone does | Result |
|---|---|---|
| Calm air | Flies to B | Lands 0.98 m from the centre, at 0.8 m/s |
| Gusts of 13 m/s | Slows down, goes on | At most 1.5 m off its path |
| Fog, 6 m of sight | Slows down, waits, goes home | Could always stop 2.4 m before the edge of its sight |
| Obstacle appears 20 m ahead | Flies around it | 3.55 m away |
| Obstacle appears 8 m ahead | Brakes, then flies around it | **1.7 m away, less than the 3 m it wants** |
| One motor stops | Lands in the nearest park | Noticed after 0.26 s, lands at 0.8 m/s |
| All motors stop | Parachute after 0.76 s | **Hits the ground at 5 m/s, wherever the wind takes it** |
| Position lost | Stops by feel and sinks | **Lands where it is, on a roof if there is one** |

The same 13 scenarios also ran with other seeds, and with weight, inertia, drag and motor lag up to 20 % away from what the controller expects: 260 of 260 flights passed. The closest one came 0.9 m from an obstacle.

**What these numbers do not say:** drag, sensor noise, motor lag and parachute timing are assumed, not measured on a real drone. An obstacle that appears closer than 7.1 m will be hit, because the drone cannot stop in time.

## Checked by a second physics engine

A simulator and a controller by the same person can share the same mistake. So five of the flights also run on [MuJoCo](https://mujoco.org). They end in the same place, with paths at most 1.3 m apart, except beside one obstacle that the two passed on opposite sides. [DESIGN.md](DESIGN.md) has the details, and what the two still share.

## Engineered part by part

![Workshop drawing](cad/octocopter.svg)

The drone is 73 parts written in Python with [build123d](https://github.com/gumyr/build123d), which is free and open source, unlike SolidWorks. The [STEP file](cad/octocopter.step) is made for SolidWorks, FreeCAD and similar programs. A script opened it again, but nobody has opened it in SolidWorks yet.

**It exposed a crash.** The simulator had flown with a guessed weight. With the values from this model, 8 of 60 varied flights with gusts and a dead motor failed, and the worst one hit the ground at 25.5 m/s. After [two changes to the motor control](DESIGN.md#the-drone-part-by-part), all 60 pass.

## Try it

It needs Python 3.12 or newer. Nothing is installed outside the folder.

```bash
python3.12 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev,crosscheck]"

python -m sky_route_sim scenarios --check   # 13 flights, logs in runs/
python -m sky_route_sim montecarlo          # 260 varied flights
python -m pytest                            # needs ffmpeg for the video tests
python crosscheck/mujoco_check.py
python design/budget.py                     # power, braking, battery and parachute
```

The website, on your own computer:

```bash
python web/build.py && python -m http.server -d web/dist 8123     # then open http://localhost:8123
pip install -r web/requirements.txt && python -m pytest web/test_page.py -n 4     # needs Google Chrome
```

CAD needs its own folder, because the library is large (about 600 MB):

```bash
python3.13 -m venv cad/.venv && cad/.venv/bin/pip install -r cad/requirements.txt
cad/.venv/bin/python cad/check.py
cad/.venv/bin/python cad/export.py && cad/.venv/bin/python cad/drawing.py
```

The video needs Blender 4.5 and ffmpeg. Its 1,875 pictures took 46 minutes on a laptop without a graphics card, with three Blenders side by side.

```bash
export BLENDER=/path/to/blender
python blender/render.py                    # stopped? the same command goes on
python blender/overlay.py                   # titles and readings from the log, then the mp4
python blender/verify_replay.py             # does the video show what the log says?
```

| Folder | Content |
|---|---|
| `src/sky_route_sim/` | Map, planner, safety layer, drone adapter, physics, sensors, faults, flight log |
| `scenarios/` | The 13 flights: command, faults and what must happen |
| `maps/` | The made-up island, as GeoJSON and in metres |
| `design/` | Calculations |
| `cad/` | The drone as parts, its checks, STEP files and drawing |
| `crosscheck/` | The same flights on MuJoCo |
| `blender/` | Video, and the check against the log |
| `web/` | The website, and its checks in Chrome |
| `tests/` | Unit tests |

## Still to prove

Real sensors, real wind, a real motor failure, and what the parts cost. There is no Gazebo or ROS 2 version.

## Licence

[MIT](LICENSE).
