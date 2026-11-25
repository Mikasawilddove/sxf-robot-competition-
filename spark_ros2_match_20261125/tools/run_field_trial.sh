#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
unset ROS_VERSION ROS_DISTRO ROS_PYTHON_VERSION ROS_ROOT ROS_MASTER_URI
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export SPARK_ROS2_CANDIDATE="$root"
export ROS_HOME="$root/reports/ros"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=72
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export MAMBA_ROOT_PREFIX="$root/.bootstrap/mamba"
exec flock --nonblock --no-fork --conflict-exit-code 75 "/tmp/suat-spark-${UID}-competition.lock" \
  "$root/.bootstrap/bin/micromamba" --no-rc run -p "$root/.ros2" bash -c '
    set -e
    source "$SPARK_ROS2_CANDIDATE/ros2/install/setup.sh"
    exec python -B -m spark_score_nav.field_trial "$@"
  ' bash "$@"
