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

| The drone must | How it is checked |
|---|---|
| Land within 1 m of B in calm air | Scenario S0 |
| Stay within 3 m of its path in gusts of 13 m/s | Scenario S1 |
| Always be able to stop within sight in fog, with 1 m to spare | Scenario S2 |
| Pass a surprise obstacle at 20 m with 3 m to spare, and not touch one at 8 m | Scenarios S3a and S3b |
| Land softly at a mapped site after losing a motor | Scenarios S4b and S7 |
| Open the parachute within 1 s of a total power loss | Scenario S4c |
| Get home when the planner stops answering | Scenario S5 |
| Refuse points that are outside the map or were never asked for | Scenario S6 and `tests/test_mission.py` |
| Pass all of this with a drone up to 20 % heavier, lighter or slower than the controller expects | `python -m sky_route_sim montecarlo` |
| Give the same flight twice from the same seed | `tests/test_simulation.py` |
| Have exactly one answer to every combination of faults | `tests/test_states.py` |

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

## What can fail

| Failure | What it does | Still open |
|---|---|---|
| Planner stops or hangs | Heartbeat stops with it, because the work loop itself sends it. Hold, then go home | |
| Planner invents a point | The number must appear in the command, or the place must be on the map | A wrong point that you typed yourself |
| Obstacle sensor silent | Hold, then crawl to the nearest mapped landing place | It cannot see a surprise obstacle on the way |
| Position lost | Stops by feel with its motion sensor, then sinks on the height sensor | Drifts with the wind, and may land on a roof |
| No way around an obstacle | Gives up after 20 s and goes home | |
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
| Own physics, checked against MuJoCo | Gazebo with ROS 2 | Runs anywhere with a small install and repeats exactly. Gazebo would add about 1 GB |
| CAD in code with build123d | SolidWorks, FreeCAD by hand | Same sizes as the simulator, checked on every change. The STEP file opens in both programs |
| Blender EEVEE | Cycles | 3.6 s for a 1080p frame of a test scene on a laptop without a graphics card |
| Log at 50 Hz, video at 25 | 24 frames a second | Every second log line is exactly one frame, so nothing is guessed in between |

## Not proven yet

- Drag, sensor noise, motor lag and parachute timing are *assumed*.
- The mission parser is a set of fixed patterns, not a language model.
- What the parts cost is not worked out.
- Nothing here says that a real drone would be safe.
