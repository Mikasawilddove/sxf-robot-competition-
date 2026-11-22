#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd -- "$root"
if [[ $# -ne 0 ]]; then
    printf 'Usage: bash tools/run_field_match.sh\n' >&2
    exit 2
fi
exec bash "$root/tools/run_match.sh" full --at-start-a --planner path --speed fast
