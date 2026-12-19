#!/usr/bin/env bash
# Build and run the CDFR2027 action simulator.
#
#   ./build.sh build   # configure + compile
#   ./build.sh run     # build, then run the headless match + web UI
#   ./build.sh test    # build, then run the smoke test
#   ./build.sh lib     # build the embeddable shared library (no REST/executable)
#   ./build.sh clean   # remove the build directory
#
# Environment:
#   CDFR_ROBOT_DIR   path to CDFR2026-Programme-Robot
#                    (default: ../CDFR2026-Programme-Robot)
#   BUILD_DIR        build directory (default: build)
#   BUILD_TYPE       CMake build type (default: Debug)
#   LIB_BUILD_TYPE   CMake build type for `lib` (default: Release)
#   UNITY_PROJECT_DIR  Unity project to copy libsim_embed.so into
#                      (default: ../../../../Robotronik_CDFR_Sim_2027)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${SCRIPT_DIR}/build}"
BUILD_TYPE="${BUILD_TYPE:-Debug}"
CDFR_ROBOT_DIR="${CDFR_ROBOT_DIR:-${SCRIPT_DIR}/../CDFR2026-Programme-Robot}"
SIM_BINARY="${BUILD_DIR}/bin/action_simulator"
LIB_BUILD_DIR="${LIB_BUILD_DIR:-${BUILD_DIR}/lib}"
UNITY_PROJECT_DIR="${UNITY_PROJECT_DIR:-${SCRIPT_DIR}/../../../../Robotronik_CDFR_Sim_2027}"

generator=()
if command -v ninja >/dev/null 2>&1; then
    generator=(-G Ninja)
fi

do_build() {
    cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" "${generator[@]}" \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
        -DCDFR_ROBOT_DIR="${CDFR_ROBOT_DIR}"
    cmake --build "${BUILD_DIR}" --parallel
}

case "${1:-build}" in
build)
    do_build
    ;;
run)
    do_build
    exec "${SIM_BINARY}"
    ;;
test)
    do_build
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
    ;;
lib)
    LIB_BUILD_TYPE="${LIB_BUILD_TYPE:-Release}"
    cmake -S "${SCRIPT_DIR}" -B "${LIB_BUILD_DIR}" "${generator[@]}" \
        -DCMAKE_BUILD_TYPE="${LIB_BUILD_TYPE}" \
        -DCDFR_ROBOT_DIR="${CDFR_ROBOT_DIR}" \
        -DSIM_API=OFF \
        -DBUILD_TESTING=OFF
    cmake --build "${LIB_BUILD_DIR}" --target sim_embed --parallel
    LIB_FILE="${LIB_BUILD_DIR}/bin/libsim_embed.so"
    echo "Built ${LIB_FILE}"
    if [ -d "${UNITY_PROJECT_DIR}/Assets" ]; then
        PLUGIN_DIR="${UNITY_PROJECT_DIR}/Assets/Plugins/x86_64"
        PLUGIN_DST="${PLUGIN_DIR}/libsim_embed.so"
        mkdir -p "${PLUGIN_DIR}"
        if [ -f "${PLUGIN_DST}" ] && cmp -s "${LIB_FILE}" "${PLUGIN_DST}"; then
            echo "libsim_embed.so already up to date in ${PLUGIN_DIR}"
        else
            # Install with an atomic rename: overwriting a loaded shared
            # library in place (e.g. while the Unity Editor is playing)
            # corrupts its mapped code and crashes the editor.
            PLUGIN_TMP="${PLUGIN_DIR}/.libsim_embed.so.tmp"
            cp "${LIB_FILE}" "${PLUGIN_TMP}"
            mv -f "${PLUGIN_TMP}" "${PLUGIN_DST}"
            echo "Installed libsim_embed.so to ${PLUGIN_DIR}"
        fi
    else
        echo "Unity project not found at ${UNITY_PROJECT_DIR}; set UNITY_PROJECT_DIR to copy the library"
    fi
    ;;
clean)
    rm -rf "${BUILD_DIR}"
    echo "Removed ${BUILD_DIR}"
    ;;
*)
    echo "usage: $0 [build|run|test|lib|clean]" >&2
    exit 1
    ;;
esac
