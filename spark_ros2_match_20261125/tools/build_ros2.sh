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
export COLCON_HOME="$root/.colcon"
cd "$root/ros2"
"$root/.bootstrap/bin/micromamba" --no-rc run -p "$root/.ros2" bash -c '
  set -e
  colcon build --executor sequential --packages-select spark_score_nav
  source install/setup.sh
  ros2 pkg executables spark_score_nav
'
