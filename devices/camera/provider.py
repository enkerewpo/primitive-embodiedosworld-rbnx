"""RGB-D camera. Run one for each camera of the robot and choose it with `camera`."""
from io import BytesIO

import numpy as np
from PIL import Image as Picture
from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("camera")
BASE = "robonix/primitive/camera/"
newest, far = {}, 5.

import builtin_interfaces_mcp  # noqa: E402
import std_msgs_mcp  # noqa: E402
from sensor_msgs_mcp import Image  # noqa: E402
from std_msgs_mcp import Empty  # noqa: E402


def packed(message, pixels):
    stream = BytesIO()
    Picture.fromarray(pixels).save(stream, "JPEG", quality=90)
    stamp = builtin_interfaces_mcp.Time(sec=message.header.stamp.sec, nanosec=message.header.stamp.nanosec)
    return Image(header=std_msgs_mcp.Header(stamp=stamp, frame_id=message.header.frame_id), height=message.height,
                 width=message.width, encoding="jpeg", is_bigendian=0, step=0, data=stream.getvalue())


def take(kind):
    if kind not in newest:
        raise RuntimeError("No picture has arrived yet")
    return newest[kind]


@provider.mcp(BASE+"snapshot")
def snapshot(_request: Empty) -> Image:
    """Return the newest color picture as JPEG."""
    m = take("rgb")
    return packed(m, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3))


@provider.mcp(BASE+"depth_snapshot")
def depth_snapshot(_request: Empty) -> Image:
    """Return the newest depth picture as JPEG. Near is bright, and black is far away or nothing."""
    m = take("depth")
    depth = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    near = np.where(np.isfinite(depth) & (depth > 0), np.clip(1-depth/far, 0, 1), 0)
    return packed(m, (255*near).astype(np.uint8))


@provider.on_init
def initialize(config):
    global far
    try:
        c = read(config, camera="head", streams=True, depth_picture_range_m=5., wait_s=WAIT)
        far = c["depth_picture_range_m"]
        topics = {kind: f"/camera/{c['camera']}/{path}" for kind, path in dict(
            rgb="color/image_raw", depth="depth/image_raw", intrinsics="color/camera_info").items()}
        for kind in ("rgb", "depth"):
            provider.create_subscription(BASE+kind, topic=topics[kind], msg_type="Image", declare=False,
                                         callback=lambda m, kind=kind: newest.update({kind: m}))
        await_topic(provider, topics["rgb"], "Image", c["wait_s"])
    except ValueError as error:
        return Err(str(error))
    # Robonix's scene component takes the streams of any camera that offers them, so let only one do it.
    if c["streams"]:
        for kind, topic in topics.items():
            provider.declare_ros2_topic(BASE+kind, topic)
    return Ok()


if __name__ == "__main__":
    provider.run()
