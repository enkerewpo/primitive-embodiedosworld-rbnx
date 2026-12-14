#!/usr/bin/env bash
# Generate the Python types of the contracts, and build the image that runs every device of this package.
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
IMAGE="${EOW_PRIMITIVES_IMAGE:-embodiedosworld-primitives}"
BASE="${EOW_ROS_IMAGE:-ros:humble-ros-base}"

docker build --network host --build-arg BASE="$BASE" \
  --build-arg PIP_INDEX_URL="${PIP_INDEX_URL:-https://pypi.org/simple}" -t "$IMAGE" docker

# The devices share this directory, so a deployment generates the types only once.
stamp="$(cat scripts/build.sh capabilities/*.toml capabilities/lib/*/srv/* | sha256sum | cut -c1-16)-$(rbnx path root)"
if [[ "$(cat rbnx-build/stamp 2>/dev/null)" == "$stamp" && "${RBNX_BUILD_CLEAN:-}" != 1 ]]; then exit 0; fi
venv=rbnx-build/venv
[[ -x $venv/bin/python ]] || python3 -m venv $venv
$venv/bin/python -m pip install -q --index-url "${PIP_INDEX_URL:-https://pypi.org/simple}" grpcio-tools==1.76.0 pyyaml
RBNX_CODEGEN_PYTHON="$PWD/$venv/bin/python" rbnx codegen -p "$PWD" --mcp --ros2
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD/rbnx-build/codegen/ros2_idl:/idl" \
  -w /idl "$IMAGE" bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && colcon build --packages-select gripper'
echo "$stamp" > rbnx-build/stamp
