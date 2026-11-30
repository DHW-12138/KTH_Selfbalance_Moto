#!/usr/bin/env bash
set -euo pipefail
TASK_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$TASK_DIR"
exec "$TASK_DIR/.venv/bin/python" "$TASK_DIR/run_balance.py" \
  --controller roll_pid_controller:control --speed 4 --duration 10 \
  --roll-torque 20 --pulse-start 1 --pulse-duration .2 --hold \
  --output "$TASK_DIR/results/runs/viewer.csv" "$@"
