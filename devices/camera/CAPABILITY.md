---
description: Color and depth pictures of one camera.
---

# Camera

- `snapshot` (MCP) returns the newest color picture as JPEG.
- `depth_snapshot` (MCP) returns the newest depth picture as JPEG. Near is bright, and black is far away or nothing.
- `rgb`, `depth` and `intrinsics` (ROS 2) are the streams. Depth is in meters.

Take a new picture after every motion.
