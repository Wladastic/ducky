#!/usr/bin/env bash
# Build and flash the trunk board (DevKit) over USB. Optional: the port, e.g. ./flash-trunk.sh /dev/ttyACM0
source "$(dirname "$0")/tools/common.sh"
pick_port "$1"
arduino-cli compile --fqbn "$FQBN_TRUNK" --build-path build_trunk trunk
arduino-cli upload  --fqbn "$FQBN_TRUNK" -p "$PORT" --input-dir build_trunk trunk
echo "Trunk flashed. Serial console: ./monitor.sh"
