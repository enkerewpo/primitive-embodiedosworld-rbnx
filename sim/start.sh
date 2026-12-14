#!/usr/bin/env bash
# Start the simulation and its ROS 2 bridge: sim/start.sh <episode.json> [camera ...]
# EOW_POINTS=false leaves out the 3D lidar, which is slow in a large outdoor scene.
# Set EOW_HOME to a checkout of EmbodiedOSWorld, or EOW_ADDRESS=host:port if `eow serve` already runs elsewhere.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
home="${EOW_HOME:-$here/../EmbodiedOSWorld}"
image="${EOW_BRIDGE_IMAGE:-embodiedosworld-ros2}"
address="${EOW_ADDRESS:-127.0.0.1:50061}"
episode=""
if [[ -z "${EOW_ADDRESS:-}" ]]; then
  episode="$(realpath "${1:?which episode?}")"
  shift
fi
if [[ -z "$(docker images -q "$image")" ]]; then
  docker build --network host --build-arg BASE="${EOW_ROS_IMAGE:-ros:humble-ros-base}" \
    --build-arg PIP_INDEX_URL="${PIP_INDEX_URL:-https://pypi.org/simple}" -f "$home/ros2/Dockerfile" -t "$image" "$home"
fi
cameras="['$(IFS=,; echo "$*" | sed "s/,/','/g")']"

simulation=""
stop() {
  trap - EXIT INT TERM
  docker stop -t 3 eow_ros2 >/dev/null 2>&1 || true
  [[ -z "$simulation" ]] || kill "$simulation" 2>/dev/null || true
  wait
}
trap stop EXIT INT TERM

if [[ -n "$episode" ]]; then
  run="${EOW_RUNS:-$here/runs}/$(basename "${episode%.json}")-$(date +%Y%m%d-%H%M%S)"
  mkdir -p "$(dirname "$run")"
  (cd "$home" && exec ${EOW_COMMAND:-uv run eow} serve "$episode" "$run" --port "${address##*:}") &
  simulation=$!
  echo "The recording and the score go to $run"
fi
docker run --rm --init --name eow_ros2 --network host --ipc host -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" "$image" bash -c "
    source /eow/ros2/install/setup.bash
    exec ros2 launch embodiedosworld_ros2 bridge.launch.py address:=$address rate:=${EOW_RATE:-1.0} points:=${EOW_POINTS:-true} cameras:=\"$cameras\"" &
wait $!  # in the background, so that a signal ends it at once
