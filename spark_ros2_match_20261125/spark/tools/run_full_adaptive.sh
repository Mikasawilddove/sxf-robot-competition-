#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec bash "$workspace/tools/run_match.sh" full --at-start-a --confirm-start --planner path --speed fast \
    --mission-config src/suat_mission/config/mission_station_fit_adaptive.yaml "$@"
