#!/usr/bin/env bash
# Open RViz on the running simulation: sim/rviz.sh <map|robot|cloud|tf> [robot]
# map shows the map and the global costmap, robot the local costmap around the robot, cloud the points of
# the 3D lidar, and tf the frames.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
home="${EOW_HOME:-$here/../EmbodiedOSWorld}"
view="${1:?map, robot, cloud or tf?}"
robot="${2:-tiago}"
meshes="$here/runs/rviz-$robot"
image="${EOW_RVIZ_IMAGE:-embodiedosworld-rviz}"
[[ -f "$meshes/robot.urdf" ]] || (cd "$home" && EOW_RENDERER=classic uv run eow urdf "$robot" "$meshes")
if [[ -z "$(docker images -q "$image")" ]]; then
  docker build --network host -t "$image" - <<'END'
FROM osrf/ros:humble-desktop-full
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rmw-cyclonedds-cpp && rm -rf /var/lib/apt/lists/*
END
fi
exec docker run --rm --init --name "eow_rviz_$view" --network host --ipc host \
  -e DISPLAY="${DISPLAY:-:0}" -e XAUTHORITY=/tmp/.Xauthority -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v "${XAUTHORITY:-$HOME/.Xauthority}:/tmp/.Xauthority:ro" \
  -v "$here/rviz:/rviz:ro" -v "$meshes:/robot:ro" -v "$meshes:$meshes:ro" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" "$image" \
  bash -c "source /opt/ros/humble/setup.bash && exec rviz2 -d /rviz/$view.rviz --ros-args -p use_sim_time:=true"
