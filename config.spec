# Settings of the devices. Each one takes only the settings of its own group and `wait_s`, and refuses any other.
specVersion: 1
description: >-
  The robots of EmbodiedOSWorld as Robonix primitives. Every setting has a default that fits the ROS 2 bridge of
  EmbodiedOSWorld, so most devices need no configuration.

properties:
  wait_s:
    type: number
    default: 90
    minimum: 1
    x-group: All devices
    description: How long a device waits for the first message of the simulation before it fails.

  odom_topic:
    type: string
    default: /odom
    x-group: chassis
    description: Odometry that the bridge publishes.
  command_topic:
    type: string
    default: /cmd_vel
    x-group: chassis
    description: Velocity commands that the bridge takes.
  linear_m_s:
    type: number
    default: 0.3
    minimum: 0.01
    x-group: chassis
    description: Speed of `move` along a straight line.
  angular_rad_s:
    type: number
    default: 0.6
    minimum: 0.01
    x-group: chassis
    description: Speed of `move` while it turns.
  slow_down:
    type: number
    default: 0.25
    minimum: 0.01
    x-group: chassis
    description: Distance (m) or angle (rad) before the end at which `move` begins to slow down.

  scan_topic:
    type: string
    default: /scan
    x-group: lidar
    description: Laser scan of the planar lidar.
  points_topic:
    type: string
    default: /points
    x-group: lidar
    description: Point cloud of the 3D lidar.

  topic:
    type: string
    x-group: imu, gnss
    description: Topic of the sensor. The default is /imu/data for imu and /gnss/fix for gnss.

  camera:
    type: string
    default: head
    x-group: camera
    description: Name of the camera as in /camera/<name>/color/image_raw, such as head or wrist.
  streams:
    type: boolean
    default: true
    x-group: camera
    description: >-
      Offer the color, depth and calibration topics. Set it on one camera only. Services that look for a camera take
      the first one that offers its topics. The snapshots work either way.
  depth_picture_range_m:
    type: number
    default: 5
    minimum: 0.1
    x-group: camera
    description: Distance that is black in the picture of `depth_snapshot`.

  controller:
    type: string
    x-group: arm, gripper, robot_description
    description: >-
      Name of the controller. The default is /arm_controller for arm and robot_description, and /gripper_controller
      for gripper.
  frame:
    type: string
    default: base_link
    x-group: arm
    description: Frame of the poses that the arm reports.
  tool_frame:
    type: string
    default: tcp
    x-group: arm, robot_description
    description: Frame between the fingertips.
  joint_speed_rad_s:
    type: number
    default: 0.6
    minimum: 0.01
    x-group: arm
    description: Speed of the slowest joint when a command arrives on `joint_command`.

  max_width_m:
    type: number
    default: 0.08
    minimum: 0.001
    x-group: gripper
    description: Width between the open fingers.
  force_n:
    type: number
    default: 20
    minimum: 0
    x-group: gripper
    description: Force of a command that names none.
  max_force_n:
    type: number
    default: 70
    minimum: 0
    x-group: gripper
    description: Force at `relative_effort` 1.

  surroundings:
    type: array
    default: []
    x-group: robot_description
    description: >-
      Boxes that stand still around the robot, such as the table in front of a fixed arm. The planner keeps the arm
      away from them.
    items:
      type: object
      required: [name, center_m, size_m]
      properties:
        name:
          type: string
          description: Name in the messages of the planner.
        center_m:
          type: array
          items: { type: number, description: Meters. }
          description: Center [x, y, z] in the root frame of the robot.
        size_m:
          type: array
          items: { type: number, description: Meters. }
          description: Full size [x, y, z].
  max_velocity_rad_s:
    type: number
    default: 1
    minimum: 0.01
    x-group: robot_description
    description: Joint speed at `speed_scale` 1.
  max_acceleration_rad_s2:
    type: number
    default: 2
    minimum: 0.01
    x-group: robot_description
    description: Joint acceleration at `speed_scale` 1.
