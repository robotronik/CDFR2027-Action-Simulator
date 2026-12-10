#!/usr/bin/env bash
# Build and run the CDFR2027 action simulator.
#
#   ./build.sh build   # configure + compile
#   ./build.sh run     # build, then run the headless match + web UI
#   ./build.sh test    # build, then run the smoke test
#   ./build.sh clean   # remove the build directory
#
# Environment:
#   CDFR_ROBOT_DIR   path to CDFR2026-Programme-Robot
#                    (default: ../CDFR2026-Programme-Robot)
#   BUILD_DIR        build directory (default: build)
#   BUILD_TYPE       CMake build type (default: Debug)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${SCRIPT_DIR}/build}"
BUILD_TYPE="${BUILD_TYPE:-Debug}"
CDFR_ROBOT_DIR="${CDFR_ROBOT_DIR:-${SCRIPT_DIR}/../CDFR2026-Programme-Robot}"
SIM_BINARY="${BUILD_DIR}/bin/action_simulator"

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
clean)
    rm -rf "${BUILD_DIR}"
    echo "Removed ${BUILD_DIR}"
    ;;
*)
    echo "usage: $0 [build|run|test|clean]" >&2
    exit 1
    ;;
esac
