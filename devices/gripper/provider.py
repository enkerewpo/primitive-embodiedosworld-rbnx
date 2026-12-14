"""Gripper: widths in meters between the fingers. Every command only starts the motion; `state` shows how it ends."""
import math
import time

from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("gripper")
BASE = "robonix/primitive/gripper/"
settings, history = {}, []
client, publisher = None, None
wanted, closing = None, False

import gripper_pb2  # noqa: E402


def see(message):
    """The fingers hold something if they rest before they reach the commanded width."""
    from gripper.msg import GraspState, GripperState, MotionState
    tick = message.header.stamp.sec*1000+message.header.stamp.nanosec//1_000_000
    width = message.position[0]
    history.append((tick, width))
    while history[0][0] < tick-300:
        history.pop(0)
    rests = tick-history[0][0] >= 200 and max(w for _, w in history)-min(w for _, w in history) < 5e-4
    grasp = GraspState.UNKNOWN if wanted is None or closing and not rests else (
        GraspState.HOLDING if closing and width > wanted+.002 else GraspState.NOT_HOLDING)
    now = time.time()
    out = GripperState(opening_width_valid=True, opening_width_m=max(0., width), grasp_state=grasp,
                       motion_state=MotionState.STOPPED if rests else MotionState.MOVING)
    out.stamp.sec, out.stamp.nanosec = int(now), int(now % 1*1e9)
    publisher.publish(out)


def go(kind, width, effort=0., speed=0., close=False):
    global wanted, closing
    from control_msgs.action import GripperCommand
    try:
        if client is None:
            raise ValueError("The gripper is not ready")
        if speed:
            raise ValueError("The speed of this gripper cannot be set")
        if not math.isfinite(width) or not 0 <= width <= settings["max_width_m"]:
            raise ValueError(f"The width has to be from 0 to {settings['max_width_m']} m")
        if not math.isfinite(effort) or not 0 <= effort <= 1:
            raise ValueError("relative_effort has to be from 0 to 1")
    except ValueError as error:
        return kind(ok=False, message=str(error))
    closing = close or wanted is not None and width < wanted
    wanted = width
    history.clear()
    goal = GripperCommand.Goal()
    goal.command.position = float(width)
    goal.command.max_effort = effort*settings["max_force_n"] if effort else settings["force_n"]
    client.send_goal_async(goal)
    return kind(ok=True, message="")


@provider.grpc(BASE+"info")
def info(_request):
    if client is None:
        return gripper_pb2.GetGripperInfo_Response(ok=False, message="The gripper is not ready")
    return gripper_pb2.GetGripperInfo_Response(
        ok=True, grip_effort_configurable=True, opening_width_range_valid=True, min_opening_width_m=0,
        max_opening_width_m=settings["max_width_m"], gripping_force_range_valid=True, min_gripping_force_n=0,
        max_gripping_force_n=settings["max_force_n"], grip_without_expected_object_width_supported=True)


@provider.grpc(BASE+"move")
def move(request):
    return go(gripper_pb2.Move_Response, request.opening_width_m, speed=request.relative_speed)


@provider.grpc(BASE+"grip")
def grip(request):
    if request.expected_object_width_valid:
        return gripper_pb2.Grip_Response(ok=False, message="Leave the expected object width out")
    return go(gripper_pb2.Grip_Response, 0, request.relative_effort, request.relative_speed, True)


@provider.grpc(BASE+"open")
def open_(request):
    return go(gripper_pb2.Open_Response, settings.get("max_width_m", 0), speed=request.relative_speed)


@provider.grpc(BASE+"stop")
def stop(_request):
    if not history:
        return gripper_pb2.Stop_Response(ok=False, message="The gripper is not ready")
    return go(gripper_pb2.Stop_Response, min(max(0, history[-1][1]), settings["max_width_m"]), close=closing)


@provider.on_init
def initialize(config):
    global client, publisher
    from control_msgs.action import GripperCommand
    from gripper.msg import GripperState
    from rclpy.action import ActionClient
    from robonix_api.ros import RosBackend
    try:
        settings.update(read(config, controller="/gripper_controller", max_width_m=.08, force_n=20., max_force_n=70.,
                             wait_s=WAIT))
        publisher = provider.create_publisher(BASE+"state", topic="/gripper/state", msg_type=GripperState,
                                              qos="reliable", declare=False)
        topic = settings["controller"]+"/joint_states"
        provider.create_subscription(BASE+"opening", topic=topic, msg_type="JointState", callback=see, qos="reliable",
                                     declare=False)
        await_topic(provider, topic, "JointState", settings["wait_s"])
        candidate = ActionClient(RosBackend.get().node, GripperCommand, settings["controller"]+"/gripper_cmd")
        if not candidate.wait_for_server(settings["wait_s"]):
            raise ValueError(f"No controller answers at {settings['controller']}")
        client = candidate
    except ValueError as error:
        return Err(str(error))
    provider.declare_ros2_topic(BASE+"state", "/gripper/state", qos="reliable")
    return Ok()


if __name__ == "__main__":
    provider.run()
