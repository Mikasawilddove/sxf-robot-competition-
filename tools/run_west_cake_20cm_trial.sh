#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ ! -t 0 ]]; then
    printf '%s\n' 'Open this test in the operator terminal.' >&2
    exit 2
fi

set +u
source /opt/ros/noetic/setup.bash
source /home/spark/spark_noetic/devel/setup.bash
source devel/setup.bash
export PYTHONPATH="$PWD/src/suat_mission/src${PYTHONPATH:+:$PYTHONPATH}"
set -u

run=$(mktemp -d "$PWD/reports/runs/west_cake_20cm_candidate_XXXXXXXX")
printf 'Cake calibration candidate: %s\n' "$run"
python3 tools/prepare_cake_20cm_trial.py "$run"
contact_z=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["contact_mm"][2])' "$run/candidate_report.json")

# The existing stationary entry reads one fresh Enter from the operator's terminal
# before starting the shared arm executor.
exec python3 tools/west_static_pickup.py --target cake --grasp-source official-planar \
    --mission-config "$run/mission.yaml" --calibration "$run/profile.yaml" \
    --contact-z-mm "$contact_z"
