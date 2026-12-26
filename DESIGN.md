# Design

A simulated delivery drone flies from A to B over a mapped district and stays safe when wind, fog, surprise obstacles or motor failures get in the way. It is a **simulation**. Nothing here has flown.

Numbers marked *calculated* come from `design/budget.py` or `design/controllability.py`. Numbers marked *assumed* are typical values that nobody measured on a real drone.

## The number that decides

Can the drone still be steered after a motor stops? With thrust at twice the weight, *calculated*:

| Airframe | Level lift left, worst case | Turning strength left on the weakest axis |
|---|---|---|
| Quadcopter | 0.00 x weight | 0 % |
| Hexacopter | 1.33 x weight | 0 % |
| **Octocopter** | **1.41 x weight** | **41 %** |

A hexacopter can still carry its weight, but has no strength left to correct itself in one direction. So this project uses eight motors. After two failures only 8 of 28 pairs of motors leave a steerable drone. For the others there is a parachute.

## Requirements

Results are for the drone as designed, seed 1. *Varied* means 20 flights of each scenario with other seeds, and weight, inertia, drag and motor lag up to 20 % away from what the controller expects.

| The drone must | How it is checked | Result |
|---|---|---|
| Land within 1 m of B in calm air | Scenario S0 | 0.98 m. Just enough. Varied flights are allowed 1.5 m, as much as the position itself may be wrong |
| Stay within 3 m of its path in gusts of 13 m/s | S1 | 1.5 m, varied at most 2.3 m |
| Always be able to stop within sight in fog, with 1 m to spare | S2 | 2.4 m to spare |
| Pass a surprise obstacle at 20 m with 3 m to spare | S3a | 3.55 m, varied at least 3.3 m |
| Not touch a surprise obstacle at 8 m | S3b | 1.7 m, varied at least 0.9 m |
| Land softly (1.5 m/s) at a mapped site after losing a motor | S4b and S7 | 0.8 m/s |
| Open the parachute within 1 s of a total power loss | S4c | 0.76 s. It still hits the ground at 5.0 m/s, varied up to 5.4 m/s |
| Get home when the planner stops answering | S5 | Yes |
| Refuse points that are outside the map or were never asked for | S6 and `tests/test_mission.py` | Yes, the motors never start |
| Pass all of this when the drone is not as expected | `python -m sky_route_sim montecarlo` | 260 of 260 |
| Fly the same on somebody else's physics | `python crosscheck/mujoco_check.py` | See below |
| Give the same flight twice from the same seed | `tests/test_simulation.py` | Yes, on the same computer |
| Have exactly one answer to every combination of faults | `tests/test_states.py` | Yes |

## How the parts work together

```mermaid
flowchart TD
    G[GeoJSON map] --> B[Map builder<br>datum, anchor, height checks]
    T[Command in plain words] --> P[Mission parser]
    B --> K[(Map bundle, hashed)]
    K --> V[Validator]
    P --> V
    subgraph slow [Planning layer: may be late or wrong]
        P
        V
    end
    V -- mission and heartbeat, 5 Hz --> C
    E[Emergency stop] --> C
    subgraph fast [Safety layer: 50 Hz, any vehicle]
        C[State machine, fence, avoidance, timeouts]
    end
    C -- MotionIntent --> A[Octocopter adapter, 200 Hz]
    A -- 8 motor commands --> F[Physics, 400 Hz]
    F -- true motion --> S[Sensor models]
    S -- measured values only --> A
    S -- measured values only --> C
    I[Fault injector, seeded] --> F
    I --> S
    F --> L[(Flight log, 50 Hz)]
    L --> R[Blender replay] --> M[Video]
```

- The planning layer cannot reach a motor. It can only offer a mission, and the safety layer checks that mission again.
- The safety layer never sees the true motion or the injector's settings. It must notice faults from measured values.
- `MotionIntent` is the border between "where to go" and "how this vehicle does it". The same safety tests run on a ground-vehicle stub.
- One integer counter is the only clock. The computer's own clock never influences a flight.

## States

```mermaid
stateDiagram-v2
    [*] --> PREFLIGHT
    PREFLIGHT --> TAKEOFF: valid mission
    TAKEOFF --> CRUISE
    CRUISE --> SLOW: fog, wind or weak motor
    CRUISE --> AVOID: obstacle ahead
    SLOW --> CRUISE
    AVOID --> CRUISE
    CRUISE --> HOLD: input missing or way blocked
    HOLD --> CRUISE: input is back
    HOLD --> RTL: still missing
    CRUISE --> LANDING: arrived
    CRUISE --> DIVERT: motor lost
    CRUISE --> LAND_NOW: position lost or emergency stop
    CRUISE --> TERMINATE: cannot be steered any more
    LANDING --> LANDED
    RTL --> LANDED
    DIVERT --> LANDED
    LAND_NOW --> LANDED
    TERMINATE --> LANDED
```

The drawing shows the main moves. The rule behind it: a more cautious state is always allowed. From RTL (return to launch) onwards the mission never resumes, so two safety rules cannot fight each other in the air.

## The drone, part by part

[`cad/octocopter.py`](cad/octocopter.py) describes 73 parts in Python with build123d, an open-source alternative to drawing them in SolidWorks. [`octocopter.step`](cad/octocopter.step) is the result in the format that SolidWorks, FreeCAD and similar programs open.

![Workshop drawing](cad/octocopter.svg)

`cad/check.py` asks what a picture cannot answer: nothing overlaps, nothing is loose, the rotors keep 29 mm from the nearest part, the arms bend 0.83 mm at full thrust, and it weighs what the simulator flies (5.2 kg with a 0.6 kg parcel).

**It exposed a weakness in the motor control.** The simulator had flown with a guessed weight and resistance to turning. These are 60 varied flights with gusts and a dead motor (S7):

| Weight and inertia | Motor control | Passed | Hardest touchdown |
|---|---|---|---|
| Guessed, 4.0 kg | Old | 59 of 60 | 8.7 m/s |
| From the CAD model, 5.2 kg | Old | 52 of 60 | 25.5 m/s |
| From the CAD model, 5.2 kg | New | 60 of 60 | 0.8 m/s |

The old control had two faults. It corrected tilt and heading together, so a wrong heading leaned the drone the wrong way. And when the motors could not give everything it asked for, it cut the thrusts off without keeping the drone level. Now tilt and heading are corrected apart, and the drone gives up its heading first. Either change alone is not enough: 55 and 33 of 60 pass. Heading correction is also limited to a quarter of what the rotors could give, but these flights pass without that limit.

The CAD model and the simulator are checked against the same file of values.

## The same flights on other physics

A simulator and a controller written by the same person can share the same mistake. So five scenarios also fly on [MuJoCo](https://mujoco.org), an established open-source physics engine.

| Scenario | Paths at most this far apart | Touchdown, own physics and MuJoCo |
|---|---|---|
| S0 calm air | 0.01 m | 0.80 and 0.80 m/s |
| S1 gusts | 0.03 m | 0.81 and 0.80 m/s |
| S3a obstacle at 20 m | 1.30 m, but 15.4 m beside the obstacle | 0.80 and 0.81 m/s |
| S4b motor stops | 0.02 m | 0.78 and 0.78 m/s |
| S7 gusts and a dead motor | 0.71 m | 0.81 and 0.79 m/s |

In S3a the obstacle is almost in the middle of the path. A tiny difference decides whether the drone passes it left or right, and the two engines chose opposite sides. Both flights keep their distance.

S7 is touchy as well: on our own physics alone, changing the drone by 0.01 % already moves this path by 1.2 m. So S3a and S7 may differ by 2 m, and the other three by only 0.2 m. That is tight enough to notice motors that are mounted 22.5° from where the controller thinks they are.

Not independent: motor lag, the air drag formula and the sensors are still shared.

## From flight log to video

- Blender never simulates anything. It places the CAD drone at the positions in the log, one log row for each picture.
- `blender/verify_replay.py` asks Blender where the drone ended up and compares that with the raw log. The largest difference is 0.02 mm.
- Pictures are made in blocks of 125. A stopped render goes on with the block it was in. It stops by itself when less than 8 GB of disk is free, when the project passes 3 GB, or when Blender needs more than 6 GB of memory.
- **What is not to scale:** the fog is drawn 4 times thinner than the drone's sensor sees it. At its real density the viewer would only see grey.

## What can fail

| Failure | What it does | Still open |
|---|---|---|
| Planner stops or hangs | Heartbeat stops with it, because the work loop itself sends it. Hold, then go home | |
| Planner invents a point | The number must appear in the command, or the place must be on the map | A wrong point that you typed yourself |
| Obstacle sensor silent | Hold, then crawl to the nearest mapped landing place | It cannot see a surprise obstacle on the way |
| Position lost | Stops by feel with its motion sensor, then sinks on the height sensor | Drifts with the wind, and may land on a roof |
| No way around an obstacle | Gives up after 20 s and goes home | With a dead motor and something in front of the landing place, it circles until the battery rule lands it. That took 18 minutes |
| Motor weak or lost | Seen in its speed. Return home, or land at the nearest site | A broken blade on a motor that still turns at the right speed is **not** seen |
| Total power loss | Motors off, parachute | Where it comes down is up to the wind |
| Obstacle appears closer than 7.1 m | Brakes as hard as it can | It cannot stop in time. No software fixes that |
| Emergency stop | LAND NOW keeps the motors running. TERMINATE is a separate command, because motors off means falling | |
| Map missing or changed | Refuses to fly. The made-up map must be asked for by name | |

## Main choices

| Choice | Instead of | Reason |
|---|---|---|
| Drone | Self-driving car | Wind, height and rotor faults can be seen from any angle. The price: standing still is not a safe state |
| Eight motors | Four or six | 41 % turning strength left after a failure, against 0 % |
| Own physics, checked against MuJoCo | Gazebo with ROS 2 | Runs anywhere without administrator rights and repeats exactly. Gazebo with ROS 2 would add about 1 GB |
| CAD in code with build123d | SolidWorks, FreeCAD by hand | Same sizes as the simulator, checked on every change. The STEP file opens in both programs |
| Blender EEVEE | Cycles | 1,875 pictures at 1080p in 46 minutes on a laptop without a graphics card, three Blenders side by side |
| Website runs the Python files with Pyodide | The simulator again in JavaScript | One simulator to test. The price: about 8 MB to download before the first flight |
| Log at 50 Hz, video at 25 | 24 frames a second | Every second log line is exactly one frame, so nothing is guessed in between |

## Not proven yet

- Whether the parachute landing is soft enough for the drone or the parcel. 5 m/s is a fall from 1.3 m.
- Drag, sensor noise, motor lag and parachute timing are *assumed*.
- The mission parser is a set of fixed patterns, not a language model.
- What the parts cost is not worked out.
- Nothing here says that a real drone would be safe.
