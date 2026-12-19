cmake_minimum_required(VERSION 3.21)

project(CDFR2027ActionSimulator LANGUAGES C CXX)

# The imported robot sources need C++20. The simulator's own code is written in
# a deliberately C-like style, but it lives in .cpp files because it implements
# C++ classes exposed by the robot program.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
# The static robot/simulator libraries are also linked into the Unity plugin.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Threads REQUIRED)
include(CTest)

# Root of the real robot program. Only its high-level logic is compiled here;
# every hardware module is replaced by a simulator backend under src/sim.
set(CDFR_ROBOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../CDFR2026-Programme-Robot"
    CACHE PATH "Path to the CDFR2026-Programme-Robot checkout")

if(NOT EXISTS "${CDFR_ROBOT_DIR}/src/modules/core/include/Robot.hpp")
    message(FATAL_ERROR
        "CDFR_ROBOT_DIR does not look like CDFR2026-Programme-Robot: ${CDFR_ROBOT_DIR}\n"
        "Set it with -DCDFR_ROBOT_DIR=/path/to/CDFR2026-Programme-Robot")
endif()

add_subdirectory(src)
