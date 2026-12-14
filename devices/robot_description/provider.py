"""Robot description, taken from the simulation itself."""
import asyncio
import json
import time

from robonix_api import Err, Ok

from devices.robot_description.model import describe
from devices.runtime import WAIT, device, read

provider = device("robot_description")
BASE = "robonix/primitive/robot_description/"
seen, settings = {}, {}

from pick_pilot_mcp import Empty_Request, Empty_Response  # noqa: E402


@provider.mcp(BASE+"model")
async def model(_request: Empty_Request) -> Empty_Response:
    """Robot description with limits, allowed contacts and the fixed surroundings."""
    try:
        joints = dict(zip(seen["joints"].name, seen["joints"].position))
        result = await asyncio.to_thread(
            describe, seen["urdf"].data, seen["srdf"].data, joints, list(seen["arm"].joint_names), tool_frame=settings["tool_frame"],
            boxes=settings["surroundings"], speed=settings["max_velocity_rad_s"],
            acceleration=settings["max_acceleration_rad_s2"])
        return Empty_Response(ok=True, message="", result_json=json.dumps(result, allow_nan=False))
    except Exception as error:
        return Empty_Response(ok=False, message=f"INVALID_MODEL: {error!r}", result_json="{}")


@provider.on_init
def initialize(config):
    from control_msgs.msg import JointTrajectoryControllerState
    try:
        settings.update(read(config, tool_frame="tcp", controller="/arm_controller", surroundings=[],
                             max_velocity_rad_s=1., max_acceleration_rad_s2=2., wait_s=WAIT))
        for box in settings["surroundings"]:
            if set(box) != {"name", "center_m", "size_m"} or len(box["center_m"]) != 3 or len(box["size_m"]) != 3:
                raise ValueError("Each of the surroundings needs name, center_m [x, y, z] and size_m [x, y, z]")
        for key, topic, kind, qos in (
                ("urdf", "/robot_description", "String", "latched"),
                ("srdf", "/robot_description_semantic", "String", "latched"),
                ("joints", "/joint_states", "JointState", "reliable"),
                ("arm", settings["controller"]+"/controller_state", JointTrajectoryControllerState, "reliable")):
            provider.create_subscription(BASE+key, topic=topic, msg_type=kind, qos=qos, declare=False,
                                         callback=lambda m, key=key: seen.update({key: m}))
        end = time.monotonic()+settings["wait_s"]
        while len(seen) < 4:
            if time.monotonic() > end:
                raise ValueError(f"Only {', '.join(seen) or 'nothing'} arrived. Is the simulation running?")
            time.sleep(.1)
    except ValueError as error:
        return Err(str(error))
    return Ok()


if __name__ == "__main__":
    provider.run()
