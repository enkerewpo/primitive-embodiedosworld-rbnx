---
description: Planar laser scan and 3D point cloud.
---

# Lidar

- `lidar` (ROS 2) is a planar laser scan, and `lidar3d` (ROS 2) a point cloud. The deployment gets those that the
  robot has.
- `snapshot` (MCP) returns the newest scan. `ranges` starts at `angle_min`, counts counterclockwise, and is in
  meters. Angle 0 is straight ahead. A value beyond `range_max` means that nothing was hit.
