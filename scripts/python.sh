#!/usr/bin/env bash
# Run a Python program next to the devices, as a client of Robonix: scripts/python.sh <program> [argument ...]
# The program finds robonix_api, the generated types and ROS 2, and the current directory is mounted at /work.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
[[ -f "$here/rbnx-build/stamp" ]] || RBNX_PACKAGE_ROOT="$here" bash "$here/scripts/build.sh"
types=/package/rbnx-build/codegen
exec docker run --rm --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
  -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH="/robonix-api:$types/proto_gen:$types/robonix_mcp_types:/package" \
  -v "$here:/package:ro" -v "$(rbnx path robonix-api):/robonix-api:ro" -v "$PWD:/work" -w /work \
  "${EOW_PRIMITIVES_IMAGE:-embodiedosworld-primitives}" bash -c '
    source /opt/ros/$ROS_DISTRO/setup.bash
    source /package/rbnx-build/codegen/ros2_idl/install/setup.bash
    exec python3 "$@"' python "$@"
