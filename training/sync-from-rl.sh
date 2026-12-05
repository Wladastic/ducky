#!/usr/bin/env bash
# Refresh xgoduck_rl.patch and BASE from the working copy of xgoduck_rl (default ~/local_ai/xgoduck_rl).
# The patch holds every change and new file against the upstream commit in BASE; logs and checkpoints stay out (.gitignore).
set -euo pipefail
cd "$(dirname "$0")"
RL="${1:-$HOME/local_ai/xgoduck_rl}"
base=$(git -C "$RL" rev-parse HEAD)
idx=$(mktemp)
trap 'rm -f "$idx"' EXIT
cp "$RL/.git/index" "$idx"
GIT_INDEX_FILE="$idx" git -C "$RL" add -A
GIT_INDEX_FILE="$idx" git -C "$RL" diff --cached --binary "$base" > xgoduck_rl.patch
echo "$base" > BASE
GIT_INDEX_FILE="$idx" git -C "$RL" diff --cached --stat "$base" | tail -1
