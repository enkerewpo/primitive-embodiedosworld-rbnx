---
description: Width, force and grasp state of the gripper.
---

# Gripper

All calls are gRPC. They only start the motion. `state` (ROS 2) tells how it ends.

- `open` opens the fingers, `grip` closes them until they hold something, and `move` sets the width in meters.
- `stop` keeps the present width. `info` gives the limits.
- `state` holds the measured width and whether the fingers move. `grasp_state` is HOLDING if the fingers came to rest
  before they closed.
