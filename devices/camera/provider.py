"""RGB-D camera. Run one for each camera of the robot and choose it with `camera`."""
from io import BytesIO
from threading import Condition

import numpy as np
from PIL import Image as Picture
from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("camera")
BASE = "robonix/primitive/camera/"
newest, far = {}, 5.
changed = Condition()
frames = None

import builtin_interfaces_mcp  # noqa: E402
import geometry_msgs_pb2  # noqa: E402
import sensor_msgs_pb2  # noqa: E402
import std_msgs_mcp  # noqa: E402
from sensor_msgs_mcp import Image  # noqa: E402
from std_msgs_mcp import Empty  # noqa: E402


def see(kind, message):
    with changed:
        newest[kind] = message
        changed.notify_all()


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


def follow(kind, convert):
    """Pass on every new message of a kind until the caller leaves."""
    def stream(_request, context):
        last = None
        while context.is_active():
            with changed:
                if not changed.wait_for(lambda: newest.get(kind) is not last, 5):
                    continue
                last = newest[kind]
            out = convert(last)
            out.header.stamp.sec, out.header.stamp.nanosec = last.header.stamp.sec, last.header.stamp.nanosec
            yield out
    provider.grpc(BASE+(kind if convert is not placed else "extrinsics"))(stream)


def picture(m):
    out = sensor_msgs_pb2.Image(height=m.height, width=m.width, encoding=m.encoding, is_bigendian=m.is_bigendian,
                                step=m.step, data=bytes(m.data))
    out.header.frame_id = m.header.frame_id
    return out


def calibration(m):
    out = sensor_msgs_pb2.CameraInfo(height=m.height, width=m.width, distortion_model=m.distortion_model, d=m.d, k=m.k,
                                     r=m.r, p=m.p)
    out.header.frame_id = m.header.frame_id
    return out


def placed(m):
    """Where the camera was in base_link when it took the picture."""
    from rclpy.duration import Duration
    from rclpy.time import Time
    found = frames.lookup_transform("base_link", m.header.frame_id, Time.from_msg(m.header.stamp), Duration(seconds=1))
    out = geometry_msgs_pb2.TransformStamped(child_frame_id=m.header.frame_id)
    out.header.frame_id = "base_link"
    for part, names in (("translation", "xyz"), ("rotation", "xyzw")):
        for name in names:
            setattr(getattr(out.transform, part), name, getattr(getattr(found.transform, part), name))
    return out


follow("rgb", picture)
follow("depth", picture)
follow("intrinsics", calibration)
follow("intrinsics", placed)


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
    global far, frames
    from robonix_api.ros import RosBackend
    from tf2_ros import Buffer, TransformListener
    try:
        c = read(config, camera="head", streams=True, depth_picture_range_m=5., wait_s=WAIT)
        far = c["depth_picture_range_m"]
        topics = {kind: f"/camera/{c['camera']}/{path}" for kind, path in dict(
            rgb="color/image_raw", depth="depth/image_raw", intrinsics="color/camera_info").items()}
        for kind, message, qos in (
                ("rgb", "Image", 5), ("depth", "Image", 5), ("intrinsics", "CameraInfo", "reliable")):
            provider.create_subscription(BASE+kind, topic=topics[kind], msg_type=message, qos=qos, declare=False,
                                         callback=lambda m, kind=kind: see(kind, m))
        await_topic(provider, topics["rgb"], "Image", c["wait_s"])
        frames = Buffer()
        TransformListener(frames, RosBackend.get().node)
    except ValueError as error:
        return Err(str(error))
    # Robonix's scene component takes the streams of any camera that offers them, so let only one do it.
    if c["streams"]:
        for kind, topic in topics.items():
            provider.declare_ros2_topic(BASE+kind, topic)
    return Ok()


if __name__ == "__main__":
    provider.run()
