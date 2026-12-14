"""Lidar: a level scan for maps, and the points all around."""
from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("lidar")
BASE = "robonix/primitive/lidar/"
newest = None

import builtin_interfaces_mcp  # noqa: E402
import std_msgs_mcp  # noqa: E402
from lidar_mcp import GetLaserScan_Request, GetLaserScan_Response  # noqa: E402
from sensor_msgs_mcp import LaserScan  # noqa: E402


def see(message):
    global newest
    newest = message


@provider.mcp(BASE+"snapshot")
def snapshot(_request: GetLaserScan_Request) -> GetLaserScan_Response:
    """Return the newest laser scan."""
    m = newest
    if m is None:
        raise RuntimeError("No scan has arrived yet")
    stamp = builtin_interfaces_mcp.Time(sec=m.header.stamp.sec, nanosec=m.header.stamp.nanosec)
    return GetLaserScan_Response(scan=LaserScan(
        header=std_msgs_mcp.Header(stamp=stamp, frame_id=m.header.frame_id), ranges=list(m.ranges), intensities=[],
        **{k: getattr(m, k) for k in ("angle_min", "angle_max", "angle_increment", "time_increment", "scan_time",
                                      "range_min", "range_max")}))


@provider.on_init
def initialize(config):
    try:
        c = read(config, scan_topic="/scan", points_topic="/points", wait_s=WAIT)
        provider.create_subscription(BASE+"lidar", topic=c["scan_topic"], msg_type="LaserScan", callback=see,
                                     declare=False)
        await_topic(provider, c["scan_topic"], "LaserScan", c["wait_s"])
    except ValueError as error:
        return Err(str(error))
    provider.declare_ros2_topic(BASE+"lidar", c["scan_topic"])
    provider.declare_ros2_topic(BASE+"lidar3d", c["points_topic"])
    return Ok()


if __name__ == "__main__":
    provider.run()
