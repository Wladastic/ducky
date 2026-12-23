#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
dir="${1:-xgoduck_rl}"
git clone https://github.com/LuwuDynamics/xgoduck_rl.git "$dir"
git -C "$dir" checkout "$(cat "$here/BASE")"
git -C "$dir" apply --binary "$here/xgoduck_rl.patch"
echo "Done: $dir (then: cd $dir && uv sync)"
