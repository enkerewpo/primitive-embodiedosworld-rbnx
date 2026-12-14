---
description: Mobile base of the simulated robot.
---

# Chassis

The base of a simulated robot in EmbodiedOSWorld.

- `move` (gRPC) goes straight by `forward_m`, or turns by `rotate_deg`, or holds a velocity for `duration_sec` of
  simulated time. It answers when the motion has ended. It does not look at obstacles.
- `odom` (ROS 2) is the odometry, and `twist_in` (ROS 2) takes velocity commands. A command expires after 0.5 s of
  simulated time, so repeat it.

Use the navigation service to drive to a place. `move` is for the last few centimeters and for turns on the spot.
A dog and a drone also follow `linear_y`. A wheeled base ignores it.
