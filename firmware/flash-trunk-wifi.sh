#!/usr/bin/env bash
source "$(dirname "$0")/tools/common.sh"
arduino-cli compile --fqbn "$FQBN_TRUNK" --build-path build_trunk trunk
curl -F "file=@build_trunk/trunk.ino.bin" http://ducky.local/api/ota
