#!/usr/bin/env bash
#
# Build and optionally flash OpenCR firmware for wimpy robot.
#
# Usage:
#   ./build_flash.sh          # build only
#   ./build_flash.sh flash    # build and flash
#   ./build_flash.sh flash /dev/ttyACM1   # flash to specific port
#

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIBRARY_DIR="${SCRIPT_DIR}/turtlebot3_ros2"
SKETCH="${LIBRARY_DIR}/examples/turtlebot3_burger/turtlebot3_burger.ino"
BUILD_DIR="${SCRIPT_DIR}/build"
FQBN="OpenCR:OpenCR:OpenCR"
PORT="${3:-/dev/ttyACM0}"
ARDUINO_CLI="${ARDUINO_CLI:-${HOME}/.local/bin/arduino-cli}"

if ! command -v "${ARDUINO_CLI}" &>/dev/null; then
    echo "Error: arduino-cli not found at ${ARDUINO_CLI}"
    echo "Install it or set ARDUINO_CLI env var to its path."
    exit 1
fi

echo "=== Building OpenCR firmware ==="
mkdir -p "${BUILD_DIR}"
"${ARDUINO_CLI}" compile \
    --fqbn "${FQBN}" \
    --library "${LIBRARY_DIR}" \
    --output-dir "${BUILD_DIR}" \
    "${SKETCH}"

echo ""
echo "Build successful. Firmware: ${BUILD_DIR}/turtlebot3_burger.ino.bin"

if [[ "${1:-}" == "flash" ]]; then
    echo ""
    echo "=== Flashing to ${PORT} ==="
    "${ARDUINO_CLI}" upload \
        --fqbn "${FQBN}" \
        --port "${PORT}" \
        "${SKETCH}"
    echo ""
    echo "Flash complete."
else
    echo "Run with 'flash' argument to upload: ./build_flash.sh flash [port]"
fi
