"""Find colored blocks and a basket with the camera, and put one into the other. All positions are in base_link."""
import time

from code_tools import robot
import numpy as np
from PIL import Image

import client

COLORS = dict(blue=(.1, .3, .8), yellow=(.95, .75, .1), basket=(.63, .43, .28))
TABLE = .05                                 # m, height of the table top
AREA = np.array([[.28, -.35], [.74, .35]])  # m, its corners
DOWN = client.arm("inspect")["pose"]["quaternion_xyzw"]


def look():
    client.arm("move_to_named", pose_name="home", speed_scale=.8)  # out of the picture
    for attempt in range(5):
        time.sleep(1.2)  # The camera takes one picture a second, and the last one may still show the arm.
        try:
            rgb, depth, k, camera = robot.get_rgbd("external_optical_frame")
            break
        except RuntimeError:  # A new picture came while the parts of the last one were on their way.
            if attempt == 4:
                raise
    v, u = np.indices(depth.shape)
    points = np.stack(((u-k[0, 2])*depth/k[0, 0], (v-k[1, 2])*depth/k[1, 1], depth), -1)@camera[:3, :3].T+camera[:3, 3]
    stands = ((points[..., 2] > TABLE+.01) & (points[..., 2] < TABLE+.12)
              & (points[..., :2] > AREA[0]).all(-1) & (points[..., :2] < AREA[1]).all(-1))
    color = rgb/255/np.maximum(rgb.max(-1, keepdims=True)/255, .01)
    found = {}
    for name, wanted in COLORS.items():
        wanted = np.array(wanted)/max(wanted)
        found[name] = points[stands & (np.abs(color-wanted).max(-1) < .2)]
    for name, p in found.items():
        if len(p) < 30:
            raise RuntimeError(f"The camera does not see the {name}")
        found[name] = np.percentile(p, [1, 99], axis=0)
        print(name, "from", found[name][0].round(3), "to", found[name][1].round(3))
    display(Image.fromarray(rgb))
    return found


def inside(thing, basket):
    middle = thing.mean(0)[:2]
    return bool((middle > basket[0, :2]).all() and (middle < basket[1, :2]).all())


def go(x, y, z, path="free"):
    client.arm("move_to_pose", pose=dict(frame_id="base_link", position_m=[float(x), float(y), float(z)],
                                         quaternion_xyzw=DOWN), path=path, speed_scale=.8)


def put(name):
    (x, y, _), basket = found[name].mean(0), found["basket"].mean(0)
    client.call("primitive/gripper/open", {})
    go(x, y, TABLE+.17)
    go(x, y, TABLE+.025, "linear")
    client.call("primitive/gripper/grip", {"relative_effort": .5})
    go(x, y, TABLE+.2, "linear")
    go(basket[0], basket[1]+(.03 if name == "yellow" else -.03), TABLE+.2)
    go(basket[0], basket[1]+(.03 if name == "yellow" else -.03), TABLE+.11, "linear")
    client.call("primitive/gripper/open", {})
    go(basket[0], basket[1], TABLE+.2)
    print(name, "released over the basket")


found = look()
