#!/usr/bin/env bash
# Fetch the pinned pretrained checkpoints (config/base_models.yaml) in the LeRobot
# environment; see docs/skill-acquisition.md. Never commands the robot.
set -euo pipefail
cd "$(dirname "$0")/.."
venv=${LEKIWI_LEROBOT_VENV:-$HOME/.ros/lekiwi/lerobot-venv}
[[ -x $venv/bin/python ]] || { echo "$0: run scripts/install-lerobot-export.sh first" >&2; exit 1; }
exec "$venv/bin/python" scripts/fetch-base-models.py "$@"
