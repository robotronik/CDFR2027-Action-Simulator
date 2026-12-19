# 🤖 CDFR2027 Action Simulator

Headless simulator for the Robotronik CDFR robot **action logic**. It imports
the real high-level program from
[`CDFR2026-Programme-Robot/src/modules`](../CDFR2026-Programme-Robot/src/modules)
and replaces every hardware-facing module with a local, pure-software backend.

The simulator targets **local machines only**: it never opens I2C, never talks to
an Arduino or drive board, and does not use the lidar, the mat, OpenCV, or a
camera.

## Status

First framework milestone:

- [x] Builds and runs without hardware libraries or Docker.
- [x] Simulated Arduino (sensors, servos, steppers, pumps, RGB).
- [x] Simulated drive (target-following kinematics).
- [x] Lidar and mat disabled, camera reports ground-truth localisation.
- [x] Headless match: start a match and run the robot's action strategy.
- [x] Live web UI: the robot program's REST API and HTML pages.
- [x] Table/field visualisation (existing `/display` page).
- [ ] Lidar and mat simulation.

## How it is built

```
CDFR2026-Programme-Robot/src/modules   (imported, read-only)
        │
        ├── core, pathfind, defs, utils, lidarAnalize, matTypes, logger
        │
        └── hardware modules replaced by ─────────────┐
                                                       │
CDFR2027-Action-Simulator/src/sim                      ▼
        Arduino        → sim_arduino.cpp   (in-memory board)
        drive board    → sim_drive.cpp     (kinematics)
        Lidar          → sim_lidar.cpp     (disabled)
        Mat            → sim_mat.cpp       (disabled)
        Cam            → sim_cam.cpp       (ground-truth localisation)
        debug sounds   → sim_debug_sound.cpp (logged)
```

The imported sources are compiled directly from the other checkout; nothing is
copied into this repository. A small set of simulator headers in
[`src/sim/include`](src/sim/include) takes precedence over the real hardware
headers, so the imported code sees the simulated interfaces instead of I2C,
OpenCV or the RPLIDAR SDK.

The simulator's own code is C++ (it must implement the robot's C++ classes), but
it is written in a deliberately C-like style: plain structs, free functions,
fixed-size arrays, `stdint.h`/`stdbool.h` types, and C linkage for the
scenario-facing helpers.

## Requirements

- CMake ≥ 3.21
- A C++20 compiler (GCC or Clang)
- Ninja (optional, detected automatically)
- A checkout of `CDFR2026-Programme-Robot` next to this repository
- Network access on the first configure, to fetch the header-only Crow/Asio
  dependencies of the web UI (skip with `-DSIM_API=OFF`)

No Docker, OpenCV, rplidar SDK, libi2c or SQLite is needed.

## Build and run

```bash
./build.sh build   # configure + compile
./build.sh run     # build, then run the headless match + web UI
./build.sh test    # build, then run the smoke test
./build.sh clean   # remove the build directory
```

The executable is `build/bin/action_simulator`. On startup it also serves the
robot program's web UI (see [Live visualisation](#live-visualisation) below).

Point to another checkout with:

```bash
CDFR_ROBOT_DIR=/path/to/CDFR2026-Programme-Robot ./build.sh build
```

or with CMake directly:

```bash
cmake -S . -B build -G Ninja -DCDFR_ROBOT_DIR=/path/to/CDFR2026-Programme-Robot
cmake --build build
```

## Live visualisation

The simulator compiles the robot program's existing Crow REST API
(`restAPI.cpp`) against the simulator backends and serves the robot's
`html/` pages straight from the checkout. No UI code is duplicated and the
pages talk to the same `Robot` instance as the simulation loop.

```bash
./build.sh run
# then open http://localhost:8080/display
```

| Page / endpoint | Content |
|-----------------|---------|
| `/display` | Live vinyl table: field, robot pose, walls, navigation path |
| `/robot`, `/logs`, `/control`, `/lidar`, `/camera` | Other pages from the robot UI |
| `/get_global` | Full state JSON (pose, table, path, costmap) |
| `/get_robot` | Match state, strategy name, elapsed time |

Notes:

- Port `8080` (not the robot's privileged `80`); change it with
  `-DSIM_API_PORT=9000` at configure time.
- `restAPI.cpp` is copied into the build directory at configure time, with only
  the port and the absolute HTML paths rewritten. Some endpoints have no
  simulated data: `/preview` and `/objects` stay empty (no camera image), and
  lidar/mat endpoints report nothing.
- Skip the server with `./build/bin/action_simulator --no-api`, or leave it out
  of the build entirely with `-DSIM_API=OFF` (Crow/Asio are header-only and
  fetched with CMake `FetchContent` on the first configure, so the default
  build needs network access once).

## God mode

A separate loopback-only Crow server gives direct control over the simulated
world: drag the opponent and loose stones on the same table map as `/display`,
click a quarry to empty it and drag out a loose stone, change game-element
counts, press Arduino sensors, and start/pause/stop the simulation.

```bash
./build.sh run
# then open http://127.0.0.1:8081/god
```

| Page / endpoint | Content |
|-----------------|---------|
| `/god` | Table map (same rendering as `/display`) with draggable opponent and loose stones, clickable quarries, plus sensor, element and simulation controls |
| `/god/global` | Same state JSON as `/get_global`, served same-origin for the god page |
| `/god/state` | Sensors, quarries, loose stones and construction zones |
| `/god/opponent`, `/god/loose`, `/god/quarry`, `/god/wall`, `/god/tower`, `/god/sensor` | POST updates |
| `/god/start`, `/god/pause`, `/god/stop` | POST simulation control: release the start latch and resume, freeze the match loop, or stop the simulator |

Notes:

- Port `8081` on `127.0.0.1` only; change it with `-DSIM_GOD_PORT=9000`.
- Writes are queued by `sim_god.cpp` and applied at the top of the match loop,
  so the god API thread never mutates robot state directly.
- Skip it with `--no-god`, or leave it out with `-DSIM_GOD=OFF`.

## Embedded native plugin (Unity)

`./build.sh lib` configures a REST-free build (`-DSIM_API=OFF`) and builds only
the `sim_embed` shared library, then copies it to the Unity project as
`Assets/Plugins/x86_64/libsim_embed.so` (override the destination with
`UNITY_PROJECT_DIR=...`). The host owns the 50 Hz loop:

```c
#include "sim/sim_embed.h"

sim_embed_create();        /* boot the imported Robot, wait in WaitStart */
/* every 20 ms, on the main thread: */
sim_embed_step();
sim_embed_start();         /* release the start latch (also resumes) */
sim_embed_pause();
sim_embed_stop();

SimRobotInfo info;
sim_embed_get_info(&info);
SimStone stones[256];
int count = sim_embed_get_stones(stones, 256);
SimPathPoint path[256];
int found;
double length_mm;
int path_count = sim_embed_get_path(path, 256, &found, &length_mm);
int obstacles = sim_embed_obstacle_count();
int kind;
SimVec2 corners[16];
sim_embed_get_obstacle(0, &kind, corners, 16);
sim_embed_set_opponent(x, y, a);
sim_embed_destroy();
```

The API uses millimetres/degrees like the rest of the program. `sim_embed_step()`
does one simulator tick (god queue, scenario, `Robot::step()`, stone snapshot);
nothing runs on a background thread. `sim_embed_start()` after a stop creates a
fresh match. `sim_embed_set_robot_color(1|2)` selects Blue/Yellow before the
match (restarting calibration when toggled after calibration; ignored in Run).
The robot program's logger file output is replaced by `sim/sim_logger.cpp` so
an embedded host never writes next to its executable.

## The headless match

[`src/sim/scenario.cpp`](src/sim/scenario.cpp) only feeds the match inputs to
the imported `Robot` state machine; it never drives the robot itself:

1. asks for the blue team colour,
2. simulates a start-button press so calibration runs,
3. waits in `WaitStart` until the god-mode **Start** button is pressed,
4. releases the start latch to begin the match,
5. lets the robot's normal action strategy (`ExampleStrategy`) play until the
   end of the match, then re-inserts the start latch so the program exits.

Without a god server (`--no-god` or `-DSIM_GOD=OFF`) the Start request is
issued automatically, so the headless match still runs to completion.

The simulated camera reports the simulated drive's ground-truth pose, so
calibration and navigation run unmodified. The main loop runs every
`LOOP_TIME_MS` (20 ms) and logs the robot state, pose and velocity. Run it and
expect the strategy to alternate `TakeStone`, `BuildWall` and `ReturnHome`
actions, then the match to end and the program to exit cleanly.

## Repository layout

```
CMakeLists.txt              top-level build
build.sh                    build / run / clean helper
src/CMakeLists.txt          imported-source and simulator targets
src/main.cpp                headless main loop
src/sim/include/            hardware-free replacement headers
src/sim/sim_arduino.cpp     simulated Arduino board
src/sim/sim_drive.cpp       simulated drive kinematics
src/sim/sim_lidar.cpp       disabled lidar
src/sim/sim_mat.cpp         disabled mat client
src/sim/sim_cam.cpp         simulated ground-truth camera
src/sim/sim_debug_sound.cpp logged sound stubs
src/sim/sim_god.cpp         god-mode command queue applied on the main loop
src/sim/sim_god_api.cpp     loopback god-mode HTTP server
src/sim/god.html            god-mode table map and controls
src/sim/sim_embed.h/.cpp    C API for the embedded Unity plugin
src/sim/sim_logger.cpp      console-only logger for simulator builds
src/sim/scenario.cpp        headless match driver
```

## Simulator API

Scenario code can drive the simulated inputs without touching the robot's C++
interfaces:

```c
#include "sim/sim_arduino.h"

sim_arduino_set_sensor(BUTTON_SENSOR_NUM, true);   /* press the start button */
bool pressed = sim_arduino_sensor(BUTTON_SENSOR_NUM);
bool pumpOn  = sim_arduino_output(PUMP_1_NUM);     /* recorded actuator write */
```

`sim_drive.h` exposes `sim_drive_reset()` and `sim_drive_pose()` for tools and
tests. The simulated drive follows the target sent by `DriveControl` with
linear/angular inertia (acceleration and braking limits) up to 900 mm/s and
150 °/s; `sim_drive_pose()` returns its ground-truth pose.

## Limitations / next steps

- Lidar and mat are not simulated yet; the table starts with full quarries and
  empty construction zones, and only the imported actions and god mode change it.
- The opponent starts detected in its starting zone (mirrored according to the
  robot's team) instead of reported unknown; god/embed writes can move it.
- The camera is a perfect ground-truth sensor: no image, no ArUco detection.
