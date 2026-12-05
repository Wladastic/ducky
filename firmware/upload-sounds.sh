#!/usr/bin/env bash
# Send a folder of sounds to the head over Wi-Fi (ducky-cam.local). Close the camera view first.
# Usage: ./upload-sounds.sh FOLDER   (more options: python3 tools/upload_sounds.py --help)
[ -n "$1" ] || { echo "Usage: ./upload-sounds.sh FOLDER"; exit 1; }
args=(); for a in "$@"; do [ -e "$a" ] && a="$(realpath "$a")"; args+=("$a"); done
source "$(dirname "$0")/tools/common.sh"
python3 tools/upload_sounds.py "${args[@]}"
