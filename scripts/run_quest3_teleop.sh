#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"

task_name="${1:-IsaacContrib-PickPlace-Locomanipulation-G1-Abs}"
if [[ $# -gt 0 ]]; then
    shift
fi

exec uv run --extra isaacsim --extra teleop isaaclab teleop run \
    --task "$task_name" \
    --cloudxr_env cloudxrjs \
    --xr --viz none "$@"
