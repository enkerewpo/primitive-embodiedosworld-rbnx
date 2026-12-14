"""Arm: measured state, joint commands, and the timed trajectories that the arm manipulation service plans."""
from collections import OrderedDict
import json
from threading import Condition
from uuid import uuid4

from robonix_api import Err, Ok

from devices.runtime import WAIT, await_topic, device, read

provider = device("arm")
BASE = "robonix/primitive/arm/"
REST = .02       # rad/s
changed = Condition()
runs, settings = OrderedDict(), {}
measured, client, frames, active = None, None, None, None

from pick_pilot_mcp import Empty_Request, Empty_Response, Exchange_Request, Exchange_Response  # noqa: E402


def see(message):
    global measured
    with changed:
        measured = message
        changed.notify_all()


def rests():
    return active is None and max(map(abs, measured.feedback.velocities)) < REST


def tool():
    from rclpy.time import Time
    t = frames.lookup_transform(settings["frame"], settings["tool_frame"], Time()).transform
    return dict(frame_id=settings["frame"], position_m=[t.translation.x, t.translation.y, t.translation.z],
                quaternion_xyzw=[t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])


def capabilities():
    return dict(execute_trajectory=True, stop=True, ensure_enabled=False, native_joint_move=False,
                native_pose_move=False, native_linear_move=False, frame_id=settings["frame"])


def state():
    stationary = rests()
    return dict(joint_names=list(measured.joint_names), joints_rad=list(measured.feedback.positions), pose=tool(),
                stationary=stationary, enabled=True, ready=stationary, faults=[])


def start(trajectory):
    """Hand a trajectory to the controller and keep track of how it ends."""
    global active
    from control_msgs.action import FollowJointTrajectory
    name = uuid4().hex
    with changed:
        if active is not None:
            raise RuntimeError("BUSY: the arm still follows a trajectory")
        active, runs[name] = name, dict(state="PENDING", message="")
        while len(runs) > 64:
            runs.popitem(last=False)

    def end(result, message=""):
        global active
        with changed:
            runs[name].update(state=result, message=message)
            active = None
            changed.notify_all()

    def done(future):
        answer = future.result()
        result = {4: "SUCCEEDED", 5: "CANCELED"}.get(answer.status, "FAILED")
        end(result, answer.result.error_string)

    def accepted(future):
        goal = future.result()
        if not goal.accepted:
            return end("FAILED", "The controller refused the trajectory")
        runs[name].update(state="RUNNING", goal=goal)
        goal.get_result_async().add_done_callback(done)

    client.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory)).add_done_callback(accepted)
    return dict(run_id=name, state="RUNNING")


def timed(names, points):
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    return JointTrajectory(joint_names=list(names), points=[JointTrajectoryPoint(
        positions=p["positions"], velocities=p.get("velocities", []), accelerations=p.get("accelerations", []),
        time_from_start=Duration(**p["time_from_start"])) for p in points])


def command(message):
    """A joint command takes the time that the slowest joint needs at `joint_speed_rad_s`."""
    now = dict(zip(measured.joint_names, measured.feedback.positions))
    wanted = {n: q for n, q in zip(message.name, message.position) if n in now}
    goal = {**now, **wanted}
    seconds = max(.1, max(abs(goal[n]-now[n]) for n in now)/settings["joint_speed_rad_s"])
    still = [0.]*len(now)
    when = dict(sec=int(seconds), nanosec=int(seconds % 1*1e9))
    try:
        start(timed(now, [dict(positions=[goal[n] for n in now], velocities=still, time_from_start=when)]))
    except RuntimeError as error:
        print(f"[arm] joint command dropped: {error}", flush=True)


def status(name):
    """A heavy arm swings for a moment after the controller is done, so a run only succeeds once the arm rests."""
    run = runs.get(name)
    if run is None:
        return dict(state="NOT_FOUND", message="")
    swings = run["state"] == "SUCCEEDED" and active is None and not rests()
    return dict(state="RUNNING" if swings else run["state"], message=run["message"])


def stop():
    with changed:
        if active is not None:
            changed.wait_for(lambda: active is None or "goal" in runs[active], 5)
            if active is not None:
                runs[active]["goal"].cancel_goal_async()
        return dict(stopped=bool(changed.wait_for(rests, 5)))


def answer(kind, function, *arguments):
    try:
        if client is None:
            raise RuntimeError("DEVICE_NOT_READY: the arm is not initialized")
        return kind(ok=True, message="", result_json=json.dumps(function(*arguments), allow_nan=False))
    except Exception as error:
        return kind(ok=False, message=str(error) or type(error).__name__, result_json="{}")


@provider.mcp(BASE+"arm_capabilities")
def arm_capabilities(_request: Empty_Request) -> Empty_Response:
    """What the arm can do, and the frame of its poses."""
    return answer(Empty_Response, capabilities)


@provider.mcp(BASE+"state_snapshot")
def state_snapshot(_request: Empty_Request) -> Empty_Response:
    """Measured joints and tool pose, and whether the arm is at rest and ready."""
    return answer(Empty_Response, state)


@provider.mcp(BASE+"execute_trajectory")
def execute_trajectory(request: Exchange_Request) -> Exchange_Response:
    """Start a timed joint trajectory and return its run_id."""
    def run():
        t = json.loads(request.request_json)["trajectory"]
        return start(timed(t["joint_names"], t["points"]))
    return answer(Exchange_Response, run)


@provider.mcp(BASE+"trajectory_status")
def trajectory_status(request: Exchange_Request) -> Exchange_Response:
    """State of the trajectory with the given operation_id."""
    return answer(Exchange_Response, lambda: status(json.loads(request.request_json)["operation_id"]))


@provider.mcp(BASE+"stop_motion")
def stop_motion(_request: Empty_Request) -> Empty_Response:
    """Stop the arm where it is and confirm that it rests."""
    return answer(Empty_Response, stop)


@provider.on_init
def initialize(config):
    global client, frames
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import Point, Pose, Quaternion
    from rclpy.action import ActionClient
    from robonix_api.ros import RosBackend
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformException, TransformListener
    try:
        settings.update(read(config, controller="/arm_controller", frame="base_link", tool_frame="tcp",
                             joint_speed_rad_s=.6, wait_s=WAIT))
        node = RosBackend.get().node
        frames = Buffer()
        initialize.listener = TransformListener(frames, node)
        states = provider.create_publisher(BASE+"joint_states", topic="/arm/joint_states", msg_type="JointState",
                                           qos="reliable", declare=False)
        poses = provider.create_publisher(BASE+"end_pose", topic="/arm/end_pose", msg_type="Pose", qos="reliable",
                                          declare=False)

        def forward(message):
            see(message)
            feedback = message.feedback
            states.publish(JointState(header=message.header, name=message.joint_names, position=feedback.positions,
                                      velocity=feedback.velocities))
            try:
                t = tool()
            except TransformException:
                return
            poses.publish(Pose(position=Point(**dict(zip("xyz", t["position_m"]))),
                               orientation=Quaternion(**dict(zip("xyzw", t["quaternion_xyzw"])))))

        from control_msgs.msg import JointTrajectoryControllerState
        topic = settings["controller"]+"/controller_state"
        provider.create_subscription(BASE+"controller_state", topic=topic, msg_type=JointTrajectoryControllerState,
                                     callback=forward, qos="reliable", declare=False)
        await_topic(provider, topic, JointTrajectoryControllerState, settings["wait_s"])
        client = ActionClient(node, FollowJointTrajectory, settings["controller"]+"/follow_joint_trajectory")
        if not client.wait_for_server(settings["wait_s"]):
            raise ValueError(f"No controller answers at {settings['controller']}")
    except ValueError as error:
        return Err(str(error))
    provider.create_subscription(BASE+"joint_command", topic="/arm/joint_command", msg_type="JointState",
                                 callback=command, qos="reliable", declare=False)
    provider.declare_ros2_topic(BASE+"joint_states", "/arm/joint_states", qos="reliable")
    provider.declare_ros2_topic(BASE+"end_pose", "/arm/end_pose", qos="reliable")
    provider.declare_ros2_topic(BASE+"joint_command", "/arm/joint_command", qos="reliable")
    return Ok()


@provider.on_shutdown
def shutdown():
    if client is not None:
        stop()
    return Ok()


if __name__ == "__main__":
    provider.run()
