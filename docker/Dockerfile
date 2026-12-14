ARG BASE=ros:humble-ros-base
FROM ${BASE}
ARG PIP_INDEX_URL=https://pypi.org/simple
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-control-msgs ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
# The arm manipulation service plans with the same version of MuJoCo.
RUN python3 -m pip install --no-cache-dir "grpcio>=1.80" "protobuf>=6.33.6,<8" "mcp>=1.27,<2" "fastmcp>=3,<5" \
      "pyyaml>=6" "numpy<2" scipy pillow mujoco==3.17.0
