#!/usr/bin/env bash
[ -n "$1" ] || { echo "Usage: ./upload-sounds.sh FOLDER"; exit 1; }
args=(); for a in "$@"; do [ -e "$a" ] && a="$(realpath "$a")"; args+=("$a"); done
source "$(dirname "$0")/tools/common.sh"
python3 tools/upload_sounds.py "${args[@]}"
