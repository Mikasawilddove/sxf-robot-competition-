#!/usr/bin/env bash
# Separate terminal entry; delegates all actions and the sole Enter to the formal full launcher.
set -u
cd -- "$(dirname -- "$0")/.."
printf 'Spark full flat test | workspace: %s\n' "$PWD"
printf 'Place the robot at A, facing D. The formal launcher below waits for one Enter.\n'
printf 'Keep spark1/spark2 tasks stopped while this shared robot test runs.\n\n'
bash tools/run_field_match.sh
result=$?
printf '\nFull flat entry exited with code %s. Logs remain above.\n' "$result"
exec bash --noprofile --norc
