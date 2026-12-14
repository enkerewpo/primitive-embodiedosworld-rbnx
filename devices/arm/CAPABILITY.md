---
description: State of the arm, joint commands and timed trajectories.
---

# Arm

- `joint_states` and `end_pose` (ROS 2) are measured. The pose is that of the point between the fingertips, in
  `base_link`.
- `joint_command` (ROS 2) moves the named joints to a position. It does not look at obstacles.
- `arm_capabilities`, `state_snapshot`, `execute_trajectory`, `trajectory_status` and `stop_motion` (MCP) serve the
  arm manipulation service.

Use the arm manipulation service to move the arm. It plans around the robot itself and the surroundings.
