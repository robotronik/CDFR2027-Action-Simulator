set(ROBOT_MODULES "${CDFR_ROBOT_DIR}/src/modules")

# Include order matters: src/sim/include comes first so the simulator's
# hardware-free headers (drive_interface.h, lidar/Lidar.hpp, mat/Mat.hpp,
# vision/Cam.hpp, utils/debugSound.hpp) win over the real ones.
add_library(robot_import INTERFACE)
target_include_directories(robot_import INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/sim/include"
    "${ROBOT_MODULES}/core/include"
    "${ROBOT_MODULES}/defs/include"
    "${ROBOT_MODULES}/pathfind/include"
    "${ROBOT_MODULES}/lidar/include"
    "${ROBOT_MODULES}/mat/include"
    "${ROBOT_MODULES}/utils/include"
    "${ROBOT_MODULES}/i2c/include"
)
# The camera is replaced by the simulator: keep SensorControl from probing it.
target_compile_definitions(robot_import INTERFACE EMULATE_CAM)
target_compile_options(robot_import INTERFACE -Wall -Wextra -Wno-unused-parameter)

# High-level robot logic, imported from the real program. Hardware modules
# (i2c, lidar, mat, vision, restAPI, db) are intentionally not compiled.
add_library(robot_logic STATIC
    "${ROBOT_MODULES}/core/src/Robot.cpp"
    "${ROBOT_MODULES}/core/src/ActuatorsControl.cpp"
    "${ROBOT_MODULES}/core/src/SensorControl.cpp"
    "${ROBOT_MODULES}/core/src/tableState.cpp"
    "${ROBOT_MODULES}/core/src/MainActionFSM.cpp"
    "${ROBOT_MODULES}/core/src/calibration.cpp"
    "${ROBOT_MODULES}/core/src/manual_mode.cpp"
    "${ROBOT_MODULES}/core/src/ElementalAction/BuildAction.cpp"
    "${ROBOT_MODULES}/core/src/ElementalAction/CalibrationAction.cpp"
    "${ROBOT_MODULES}/core/src/ElementalAction/NavHomeAction.cpp"
    "${ROBOT_MODULES}/core/src/ElementalAction/TakeStoneAction.cpp"
    "${ROBOT_MODULES}/core/src/ElementalAction/WaitAction.cpp"
    "${ROBOT_MODULES}/core/src/Strategy/ExampleStrategy.cpp"
    "${ROBOT_MODULES}/core/src/navigation/driveControl.cpp"
    "${ROBOT_MODULES}/core/src/navigation/navigation.cpp"

    "${ROBOT_MODULES}/pathfind/src/pathfind.cpp"
    "${ROBOT_MODULES}/pathfind/src/astar.cpp"

    "${ROBOT_MODULES}/defs/src/structs.cpp"
    "${ROBOT_MODULES}/lidar/src/lidarAnalize.cpp"
    "${ROBOT_MODULES}/mat/src/matTypes.cpp"
    "${ROBOT_MODULES}/utils/src/logger.cpp"
)
target_link_libraries(robot_logic PUBLIC robot_import Threads::Threads)

# Simulator backends: plain C-style translation units implementing the robot's
# hardware-facing C++ interfaces (Arduino, drive_interface, Lidar, Mat, Cam).
add_library(robot_sim_backend STATIC
    sim/sim_arduino.cpp
    sim/sim_drive.cpp
    sim/sim_lidar.cpp
    sim/sim_mat.cpp
    sim/sim_cam.cpp
    sim/sim_debug_sound.cpp
)
target_link_libraries(robot_sim_backend PUBLIC robot_import Threads::Threads)

add_executable(action_simulator
    main.cpp
    sim/scenario.cpp
)
target_link_libraries(action_simulator PRIVATE robot_logic robot_sim_backend)

if(BUILD_TESTING)
    add_test(NAME headless_demo COMMAND action_simulator)
    set_tests_properties(headless_demo PROPERTIES TIMEOUT 150)
endif()
