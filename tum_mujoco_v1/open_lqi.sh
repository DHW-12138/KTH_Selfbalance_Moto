#!/usr/bin/env bash
# Gain-scheduled LQI demo: 3D view + LQI signal panels. Extra args pass through,
# e.g. ./open_lqi.sh --speed 8 --roll-torque 40
set -euo pipefail
TASK_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$TASK_DIR"
exec python3 "$TASK_DIR/run_dashboard.py" --lqi --output "$TASK_DIR/results/runs/lqi_dashboard.csv" "$@"
