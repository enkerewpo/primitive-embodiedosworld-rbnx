#!/usr/bin/env bash
# Run one device in a container: start.sh <device>. `rbnx boot` does this.
set -euo pipefail
device="${1:?which device?}"
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
name="${RBNX_INSTANCE_NAME:-$device}"
docker rm -f "eow_primitive_$name" >/dev/null 2>&1 || true  # left over if an earlier boot was cut short
exec docker run --rm --init --name "eow_primitive_$name" --network host --ipc host \
  -e ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}" -e RBNX_INSTANCE_NAME="$name" \
  -e ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-127.0.0.1}" \
  -e ROBONIX_ADVERTISE_HOST="${ROBONIX_ADVERTISE_HOST:-127.0.0.1}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}" \
  -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/robonix-api:/package/rbnx-build/codegen/proto_gen:/package/rbnx-build/codegen/robonix_mcp_types:/package \
  -v "$PWD:/package:ro" -v "$(rbnx path robonix-api):/robonix-api:ro" -w /package \
  "${EOW_PRIMITIVES_IMAGE:-embodiedosworld-primitives}" bash -c "
    source /opt/ros/\$ROS_DISTRO/setup.bash
    source rbnx-build/codegen/ros2_idl/install/setup.bash
    exec python3 -m devices.$device.provider"
