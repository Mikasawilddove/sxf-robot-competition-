#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")/.."
scope=${1:-full}
if [[ "$scope" != full && "$scope" != cake-only ]]; then
    printf 'Usage: bash tools/run_field_match.sh [full|cake-only]\n' >&2
    exit 2
fi
exec bash tools/run_match.sh "$scope" --at-start-a --planner path --speed fast
