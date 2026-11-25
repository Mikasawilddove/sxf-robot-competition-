#!/usr/bin/env bash
set -e
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
exec bash "$root/spark_ros2_match_20261125/tools/run_ros2_match.sh" full \
    --fast-perception --fast-handoff --record-arm-sweep --parallel-arm --confirm-start "$@"
