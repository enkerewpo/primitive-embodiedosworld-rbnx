"""Drive to several places and write down how it went: tools/visit.py <places.json> <output directory>

places.json holds {"name": [x, y, yaw], ...} in the map frame. The output directory gets results.json and map.png.
"""
import json
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image
from robonix_api.ros import RosBackend

import client

places, output = json.loads(Path(sys.argv[1]).read_text()), Path(sys.argv[2])
output.mkdir(parents=True, exist_ok=True)
seen = {}


def watch():
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile
    ros = RosBackend.get()
    ros.create_subscription(Odometry, "/odom", lambda m: seen.update(odometry=m), 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ros.node.create_subscription(OccupancyGrid, "/map", lambda m: seen.update(map=m), latched)
    while "odometry" not in seen:
        time.sleep(.1)


def now():
    stamp = seen["odometry"].header.stamp
    return stamp.sec+stamp.nanosec/1e9


def save_map():
    grid = seen["map"]
    cells = np.array(grid.data, np.int8).reshape(grid.info.height, grid.info.width)
    Image.fromarray(np.where(cells < 0, 205, 254-np.clip(cells, 0, 100)*2.54).astype(np.uint8)[::-1]).save(output/"map.png")
    return dict(resolution=grid.info.resolution, origin=[grid.info.origin.position.x, grid.info.origin.position.y])


watch()
rows = []
for name, (x, y, yaw) in places.items():
    begin = now()
    state, detail = client.navigate(x, y, yaw)
    time.sleep(1)
    pose = client.call("service/map/get_pose")
    rows.append(dict(place=name, goal=[x, y, yaw], state=state, detail=detail, start_s=begin, end_s=now(),
                     reported=[pose.x, pose.y, pose.theta]))
    print(f"{name:20} {state:10} {now()-begin:6.1f} s  {detail}", flush=True)
(output/"results.json").write_text(json.dumps(dict(map=save_map(), drives=rows), indent=2)+"\n")
RosBackend.get().shutdown()
