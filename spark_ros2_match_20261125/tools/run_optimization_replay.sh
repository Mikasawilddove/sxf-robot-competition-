#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
unset ROS_VERSION ROS_DISTRO ROS_PYTHON_VERSION ROS_ROOT ROS_MASTER_URI
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export ROS_HOME="$root/reports/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=72
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export MAMBA_ROOT_PREFIX="$root/.bootstrap/mamba"
cd "$root"
mkdir -p reports
run=$(mktemp -d "$root/reports/optimization_replay.XXXXXX")
echo "ROS 2 recorded-data replay. No robot motion is commanded."
echo "Reports: $run"
"$root/.bootstrap/bin/micromamba" --no-rc run -p "$root/.ros2" bash -c '
  set -e
  source ros2/install/setup.sh
  python -B tools/compare_handoff.py --dds
  python -B tools/compare_speed.py --context --report "$1/speed_comparison.json"
' bash "$run" 2>&1 | tee "$run/replay.log"
echo "Replay passed."
