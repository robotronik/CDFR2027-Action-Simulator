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
- [x] Lidar, mat and camera disabled.
- [x] Headless demo: start a match, skip calibration, drive waypoints.
- [ ] Table/field visualisation.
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
        Cam            → sim_cam.cpp       (disabled)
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

No Docker, OpenCV, rplidar SDK, libi2c or SQLite is needed.

## Build and run

```bash
./build.sh build   # configure + compile
./build.sh run     # build, then run the headless demo
./build.sh test    # build, then run the smoke test
./build.sh clean   # remove the build directory
```

The executable is `build/bin/action_simulator`.

Point to another checkout with:

```bash
CDFR_ROBOT_DIR=/path/to/CDFR2026-Programme-Robot ./build.sh build
```

or with CMake directly:

```bash
cmake -S . -B build -G Ninja -DCDFR_ROBOT_DIR=/path/to/CDFR2026-Programme-Robot
cmake --build build
```

## The headless demo

[`src/sim/scenario.cpp`](src/sim/scenario.cpp) drives the imported
`Robot` state machine:

1. asks for the blue team colour,
2. simulates a start-button press,
3. enables manual mode to skip camera calibration (there is no camera),
4. asks `Navigation`/`DriveControl` to drive four waypoints,
5. stops the match and lets the robot reach the `Fin` state.

The main loop runs every `LOOP_TIME_MS` (20 ms) and logs the robot state, pose
and velocity. Run it and expect the four waypoints to be reported reached, then
the program to exit cleanly.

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
src/sim/sim_cam.cpp         disabled camera + frame transforms
src/sim/sim_debug_sound.cpp logged sound stubs
src/sim/scenario.cpp        headless demo scenario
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

`sim_drive.h` exposes `sim_drive_reset()` for tools and tests. The simulated
drive follows the target sent by `DriveControl` at 800 mm/s and 180 °/s.

## Limitations / next steps

- The field, lidar and mat are not simulated yet; the table stays at its
  default state.
- Calibration cannot use a camera, so the demo enters manual mode. A future
  step can provide a simulated localisation source.
- No GUI and no REST API yet.
