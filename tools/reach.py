"""Send the arm to random poses and measure where it arrives.

tools/reach.py <output.json> <count> <min x> <min y> <min z> <max x> <max y> <max z>

The box is in the frame of the arm. The tool keeps the tilt of the posture home and turns by up to 40 degrees about the vertical.
"""
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

import client

output, count, box = Path(sys.argv[1]), int(sys.argv[2]), np.array(sys.argv[3:], float).reshape(2, 3)
random, rows = np.random.default_rng(0), []
client.arm("move_to_named", pose_name="home", speed_scale=.8)
start = client.arm("inspect")["pose"]
for i in range(count):
    turn = Rotation.from_euler("z", random.uniform(-40, 40), degrees=True)*Rotation.from_quat(start["quaternion_xyzw"])
    goal = dict(frame_id=start["frame_id"], position_m=random.uniform(*box).round(4).tolist(),
                quaternion_xyzw=turn.as_quat().tolist())
    begin = time.monotonic()
    try:
        result = client.arm("move_to_pose", pose=goal, path="free", speed_scale=.8)
        state, message = result["state"], result["message"]
    except RuntimeError as error:
        state, message = "REFUSED", str(error)
    row = dict(goal=goal, state=state, message=message, seconds=round(time.monotonic()-begin, 2))
    if state == "SUCCEEDED":
        there = client.arm("inspect")["pose"]
        row["position_error_mm"] = 1000*math.dist(there["position_m"], goal["position_m"])
        apart = Rotation.from_quat(there["quaternion_xyzw"])*turn.inv()
        row["angle_error_deg"] = math.degrees(apart.magnitude())
    rows.append(row)
    print(i+1, state, row["seconds"], "s", round(row.get("position_error_mm", -1), 2), "mm", message, flush=True)
output.write_text(json.dumps(rows, indent=1)+"\n")
