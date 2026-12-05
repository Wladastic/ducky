#!/usr/bin/env bash
# Build and flash the head board (ESP32-S3-CAM) over USB. Optional: the port, e.g. ./flash-head.sh /dev/ttyACM1
source "$(dirname "$0")/tools/common.sh"
pick_port "$1"
arduino-cli compile --fqbn "$FQBN_HEAD" --build-path build_cam cam
arduino-cli upload  --fqbn "$FQBN_HEAD" -p "$PORT" --input-dir build_cam cam
echo "Head flashed. Serial console: ./monitor.sh   Sounds: ./upload-sounds.sh FOLDER"
