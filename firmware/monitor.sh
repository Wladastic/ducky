#!/usr/bin/env bash
source "$(dirname "$0")/tools/common.sh"
pick_port "$1"
arduino-cli monitor -p "$PORT" -c baudrate=115200
