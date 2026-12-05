#!/usr/bin/env bash
# Serial console of a board on USB (Ctrl+C ends it). Optional: the port.
source "$(dirname "$0")/tools/common.sh"
pick_port "$1"
arduino-cli monitor -p "$PORT" -c baudrate=115200
