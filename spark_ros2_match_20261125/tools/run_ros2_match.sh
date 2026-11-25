#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
readonly match_scope=${1:-cake-only}
if [[ "$match_scope" != cake-only && "$match_scope" != full ]]; then
  echo "Usage: bash $0 [cake-only|full] [--fast-perception] [--fast-handoff] [--record-arm-sweep] [--parallel-arm] [--control-hz=20|30|40] [--confirm-start] [--describe]" >&2
  exit 2
fi
export SUAT_FAST_PERCEPTION=false
export SUAT_FAST_HANDOFF=false
export SUAT_RECORD_ARM_SWEEP=false
export SUAT_PARALLEL_ARM=false
export SUAT_PATH_CONTROL_HZ=20
describe=false
start_args=()
if (( $# )); then shift; fi
for option in "$@"; do
  case "$option" in
    --fast-perception) export SUAT_FAST_PERCEPTION=true ;;
    --fast-handoff) export SUAT_FAST_HANDOFF=true ;;
    --record-arm-sweep) export SUAT_RECORD_ARM_SWEEP=true ;;
    --parallel-arm) export SUAT_PARALLEL_ARM=true ;;
    --control-hz=20|--control-hz=30|--control-hz=40) export SUAT_PATH_CONTROL_HZ="${option#*=}" ;;
    --confirm-start) start_args=(--confirm-start) ;;
    --describe) describe=true ;;
    *) echo "Unknown option: $option" >&2; exit 2 ;;
  esac
done
printf 'ROS 2 mission scope: %s | fast perception: %s | fast handoff: %s\n' \
  "$match_scope" "$SUAT_FAST_PERCEPTION" "$SUAT_FAST_HANDOFF"
printf 'Path control target frequency: %s Hz\n' "$SUAT_PATH_CONTROL_HZ"
if (( ${#start_args[@]} )); then
  echo 'Two Enter confirmations: prepare and align, then start the match.'
fi
if [[ "$match_scope" == full ]]; then
  echo 'Full match: one cake followed by nine ordinary blocks.'
fi
if [[ "$SUAT_RECORD_ARM_SWEEP" == true ]]; then
  echo 'Arm sweep recording enabled for unfold, left swing and post-release stow.'
fi
if [[ "$SUAT_PARALLEL_ARM" == true ]]; then
  echo 'Parallel arm handoff enabled on A departure, delivery and post-release travel.'
fi
if [[ "$describe" == true ]]; then exit 0; fi

exec 9>"/tmp/suat-spark-${UID}-competition.lock"
if ! flock -n 9; then
  echo "Another Spark-I entry owns the robot. End that run before starting this candidate." >&2
  exit 75
fi

mkdir -p "$root/reports"
logs=$(mktemp -d "$root/reports/competition_controller.XXXXXX")
session=$(mktemp -d /tmp/ros2-spark.XXXXXX)
export SUAT_ROS2_TRACKER_SOCKET="$session/tracker.sock"
controller=
cleanup() {
  if [[ -n "$controller" ]]; then
    kill -TERM -- "-$controller" 2>/dev/null || true
    wait "$controller" 2>/dev/null || true
  fi
  rm -f -- "$SUAT_ROS2_TRACKER_SOCKET"
  rmdir -- "$session"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid env -u ROS_VERSION -u ROS_DISTRO -u ROS_PYTHON_VERSION -u ROS_ROOT \
  -u ROS_MASTER_URI -u ROS_HOSTNAME -u ROS_IP -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  -u COLCON_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=72 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROS_HOME="$logs/jazzy" \
  MAMBA_ROOT_PREFIX="$root/.bootstrap/mamba" \
  "$root/.bootstrap/bin/micromamba" --no-rc run -p "$root/.ros2" bash -c '
    source "$1/ros2/install/setup.sh" || exit
    exec python -B -m spark_score_nav.mission_controller
  ' bash "$root" 9>&- >"$logs/jazzy.log" 2>&1 &
controller=$!
for ((attempt=0; attempt<100; attempt++)); do
  [[ -S "$SUAT_ROS2_TRACKER_SOCKET" ]] && break
  kill -0 "$controller" 2>/dev/null || break
  sleep .1
done
if [[ ! -S "$SUAT_ROS2_TRACKER_SOCKET" ]]; then
  echo "ROS 2 controller startup failed. See $logs/jazzy.log." >&2
  exit 1
fi

cd "$root/spark"
set --
source /opt/ros/noetic/setup.bash
source /home/spark/spark_noetic/devel/setup.bash
source devel/setup.bash
port=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI="http://127.0.0.1:$port"
export ROS_HOME="$logs/noetic"
echo "ROS 2 controller log: $logs/jazzy.log"
python3 -B tools/run_competition.py "$match_scope" --at-start-a \
  --mission-config src/suat_mission/config/mission_station_fit_adaptive.yaml "${start_args[@]}"
