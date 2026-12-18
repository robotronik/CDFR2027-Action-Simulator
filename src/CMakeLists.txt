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
    "${ROBOT_MODULES}/restAPI/include"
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
    "${ROBOT_MODULES}/core/src/pathfind/Pathfind.cpp"
    "${ROBOT_MODULES}/core/src/pathfind/PathfindScene.cpp"
    "${ROBOT_MODULES}/core/src/pathfind/PathfindTakePose.cpp"

    "${ROBOT_MODULES}/pathfind/src/geom.cpp"
    "${ROBOT_MODULES}/pathfind/src/convexPathfind.cpp"
    "${ROBOT_MODULES}/pathfind/src/footprint.cpp"
    "${ROBOT_MODULES}/pathfind/src/headingDp.cpp"

    "${ROBOT_MODULES}/defs/src/structs.cpp"
    "${ROBOT_MODULES}/lidar/src/lidarAnalize.cpp"
    "${ROBOT_MODULES}/mat/src/matTypes.cpp"
    "${ROBOT_MODULES}/utils/src/logger.cpp"
)
target_link_libraries(robot_logic PUBLIC robot_import Threads::Threads)

# The imported DriveControl::update() skips polling the drive on non-ARM builds
# (it assumes an emulated I2C that returns zeros). The simulator provides a real
# simulated drive, so compile just that file as if on the robot to make it poll
# get_motion() and advance. Safe: LOG_PATH is only used in logger.cpp.
set_source_files_properties(
    "${ROBOT_MODULES}/core/src/navigation/driveControl.cpp"
    PROPERTIES COMPILE_DEFINITIONS __CROSS_COMPILE_ARM__)

# Simulator backends: plain C-style translation units implementing the robot's
# hardware-facing C++ interfaces (Arduino, drive_interface, Lidar, Mat, Cam).
add_library(robot_sim_backend STATIC
    sim/sim_arduino.cpp
    sim/sim_drive.cpp
    sim/sim_lidar.cpp
    sim/sim_mat.cpp
    sim/sim_cam.cpp
    sim/sim_stones.cpp
    sim/sim_debug_sound.cpp
    sim/sim_god.cpp
)
target_link_libraries(robot_sim_backend PUBLIC robot_import Threads::Threads)

# Live visualisation: reuse the robot program's Crow REST API and its HTML
# pages. The imported restAPI.cpp is copied at configure time and only lightly
# rewritten for the simulator: a non-privileged port and absolute paths to the
# HTML assets (which are served straight from the robot checkout).
option(SIM_API "Build the simulator REST API and web UI" ON)

if(SIM_API)
    set(SIM_API_PORT 8080 CACHE STRING "HTTP port for the simulator REST API")
    get_filename_component(SIM_HTML_ROOT "${CDFR_ROBOT_DIR}/html" ABSOLUTE)
    if(NOT EXISTS "${SIM_HTML_ROOT}/display.html")
        message(WARNING "SIM_HTML_ROOT does not contain the robot HTML pages: ${SIM_HTML_ROOT}")
    endif()

    # Crow and Asio are header-only: wire them up as INTERFACE targets to skip
    # Crow's own CMakeLists (and its optional Python probe).
    include(FetchContent)
    FetchContent_Declare(
        asio
        GIT_REPOSITORY https://github.com/chriskohlhoff/asio.git
        GIT_TAG asio-1-30-2
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR unused
    )
    FetchContent_Declare(
        Crow
        GIT_REPOSITORY https://github.com/CrowCpp/Crow.git
        GIT_TAG v1.2.0
        GIT_SHALLOW TRUE
        GIT_SUBMODULES ""
        SOURCE_SUBDIR unused
    )
    FetchContent_MakeAvailable(asio Crow)

    add_library(sim_asio INTERFACE)
    target_include_directories(sim_asio INTERFACE "${asio_SOURCE_DIR}/asio/include")

    add_library(sim_crow INTERFACE)
    target_include_directories(sim_crow INTERFACE "${crow_SOURCE_DIR}/include")
    target_link_libraries(sim_crow INTERFACE sim_asio)

    set(RESTAPI_SOURCE "${ROBOT_MODULES}/restAPI/src/restAPI.cpp")
    file(READ "${RESTAPI_SOURCE}" sim_restapi_source)
    if(NOT sim_restapi_source MATCHES "#define[ \t]+API_PORT[ \t]+80")
        message(FATAL_ERROR
            "restAPI.cpp no longer defines API_PORT 80; update the simulator patch")
    endif()
    set(sim_restapi_content "${sim_restapi_source}")
    string(REPLACE "#define API_PORT 80" "#define API_PORT ${SIM_API_PORT}"
        sim_restapi_content "${sim_restapi_content}")
    string(REPLACE "\"html/" "\"${SIM_HTML_ROOT}/"
        sim_restapi_content "${sim_restapi_content}")

    # Simulator-only routes exposing every StoneObject (stacking level,
    # vertical, carrying) through the same server as the imported REST API.
    if(NOT sim_restapi_content MATCHES "#include \"manual_mode.hpp\"")
        message(FATAL_ERROR
            "restAPI.cpp no longer includes manual_mode.hpp; update the simulator patch")
    endif()
    string(REPLACE "#include \"manual_mode.hpp\""
        "#include \"manual_mode.hpp\"\n#include \"sim/sim_api_extra.h\""
        sim_restapi_content "${sim_restapi_content}")
    if(NOT sim_restapi_content MATCHES "app\\.loglevel\\(crow::LogLevel::Warning\\)")
        message(FATAL_ERROR
            "restAPI.cpp no longer calls app.loglevel(crow::LogLevel::Warning); update the simulator patch")
    endif()
    string(REPLACE "app.loglevel(crow::LogLevel::Warning)"
        "sim_register_stone_routes(app, robot);\n    app.loglevel(crow::LogLevel::Warning)"
        sim_restapi_content "${sim_restapi_content}")
    set(SIM_RESTAPI_GENERATED "${CMAKE_CURRENT_BINARY_DIR}/sim_restAPI.cpp")
    set(sim_restapi_previous "")
    if(EXISTS "${SIM_RESTAPI_GENERATED}")
        file(READ "${SIM_RESTAPI_GENERATED}" sim_restapi_previous)
    endif()
    if(NOT sim_restapi_previous STREQUAL sim_restapi_content)
        file(WRITE "${SIM_RESTAPI_GENERATED}" "${sim_restapi_content}")
    endif()

    add_library(robot_sim_api STATIC
        "${SIM_RESTAPI_GENERATED}"
        sim/sim_api_extra.cpp)
    target_link_libraries(robot_sim_api PUBLIC
        robot_logic robot_sim_backend sim_crow Threads::Threads)

    option(SIM_GOD "Build the god-mode API and web page" ON)
    if(SIM_GOD)
        set(SIM_GOD_PORT 8081 CACHE STRING "Loopback HTTP port for the god-mode API")
        set(SIM_GOD_HTML "${CMAKE_CURRENT_SOURCE_DIR}/sim/god.html")
        add_library(robot_sim_god STATIC sim/sim_god_api.cpp)
        target_compile_definitions(robot_sim_god PRIVATE
            SIM_GOD_PORT=${SIM_GOD_PORT}
            SIM_GOD_HTML_PATH="${SIM_GOD_HTML}"
            SIM_GOD_HTML_ROOT="${SIM_HTML_ROOT}")
        target_link_libraries(robot_sim_god PUBLIC
            robot_logic robot_sim_backend sim_crow Threads::Threads)
    endif()
endif()

add_executable(action_simulator
    main.cpp
    sim/scenario.cpp
)
target_link_libraries(action_simulator PRIVATE robot_logic robot_sim_backend)
if(SIM_API)
    target_link_libraries(action_simulator PRIVATE robot_sim_api)
    target_compile_definitions(action_simulator PRIVATE
        SIM_HAS_API=1
        SIM_API_PORT=${SIM_API_PORT})
    if(SIM_GOD)
        target_link_libraries(action_simulator PRIVATE robot_sim_god)
        target_compile_definitions(action_simulator PRIVATE
            SIM_HAS_GOD=1
            SIM_GOD_PORT=${SIM_GOD_PORT})
    endif()
endif()

if(BUILD_TESTING)
    # The smoke test does not need to bind the API or god-mode ports.
    add_test(NAME headless_demo COMMAND action_simulator --no-api --no-god)
    set_tests_properties(headless_demo PROPERTIES TIMEOUT 150)
endif()
