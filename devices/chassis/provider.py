"""Base: velocity commands, odometry, and short moves measured with the odometry."""
import json
import math
from threading import Condition

from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("chassis")
BASE = "robonix/primitive/chassis/"
changed = Condition()
place, velocity, settings = None, None, {}

import chassis_pb2  # noqa: E402
import std_msgs_pb2  # noqa: E402


def see(message):
    global place
    p, q = message.pose.pose.position, message.pose.pose.orientation
    now = message.header.stamp.sec+message.header.stamp.nanosec/1e9
    with changed:
        place = now, p.x, p.y, 2*math.atan2(q.z, q.w)
        changed.notify_all()


def send(linear=0., lateral=0., angular=0.):
    from geometry_msgs.msg import Twist
    out = Twist()
    out.linear.x, out.linear.y, out.angular.z = float(linear), float(lateral), float(angular)
    velocity.publish(out)


def drive(seconds, speeds, left=None):
    """Repeat a velocity for at most `seconds` of simulated time, or until `left(dt, x, y, yaw)` is used up.

    Every odometry message brings one command, so a slow simulation gets neither more nor fewer of them.
    """
    with changed:
        begin = last = place
        turned = 0.
        while last[0]-begin[0] < seconds:
            if left is not None:
                turned += math.remainder(last[3]-previous[3], 2*math.pi) if last is not begin else 0.
                gap = left(last[1]-begin[1], last[2]-begin[2], turned)
                if gap <= 0:
                    break
                scale = min(1., max(.15, gap/settings["slow_down"]))
                send(*(scale*s for s in speeds))
            else:
                send(*speeds)
            previous = last
            if not changed.wait_for(lambda: place is not previous, 10):
                raise RuntimeError("The odometry stopped")
            last = place
        send()


@provider.grpc(BASE+"move")
def move(request):
    """Go straight by `forward_m`, or turn by `rotate_deg`, or hold a velocity for `duration_sec`."""
    c = request.command
    try:
        if velocity is None:
            raise RuntimeError("The chassis is not ready")
        if c.forward_m:
            way, speed = abs(c.forward_m), settings["linear_m_s"]
            drive(3*way/speed+5, (math.copysign(speed, c.forward_m), 0, 0), lambda x, y, _: way-math.hypot(x, y))
        elif c.rotate_deg:
            angle, speed = abs(math.radians(c.rotate_deg)), settings["angular_rad_s"]
            drive(3*angle/speed+5, (0, 0, math.copysign(speed, c.rotate_deg)), lambda x, y, turned: angle-abs(turned))
        else:
            drive(c.duration_sec or 1., (c.linear_x, c.linear_y, c.angular_z))
        answer = dict(status="done")
    except RuntimeError as error:
        answer = dict(error=str(error))
    return chassis_pb2.ExecuteMoveCommand_Response(status=std_msgs_pb2.String(data=json.dumps(answer)))


@provider.on_init
def initialize(config):
    global velocity
    try:
        settings.update(read(config, odom_topic="/odom", command_topic="/cmd_vel", linear_m_s=.3, angular_rad_s=.6,
                             slow_down=.25, wait_s=WAIT))
        odom, command = settings["odom_topic"], settings["command_topic"]
        provider.create_subscription(BASE+"odom", topic=odom, msg_type="Odometry", callback=see, qos="reliable",
                                     declare=False)
        await_topic(provider, odom, "Odometry", settings["wait_s"])
    except ValueError as error:
        return Err(str(error))
    velocity = provider.create_publisher(BASE+"twist_in", topic=command, msg_type="Twist", qos="reliable", declare=False)
    provider.declare_ros2_topic(BASE+"twist_in", command, qos="reliable")
    provider.declare_ros2_topic(BASE+"odom", odom, qos="reliable")
    return Ok()


@provider.on_shutdown
def shutdown():
    if velocity is not None:
        send()
    return Ok()


if __name__ == "__main__":
    provider.run()
