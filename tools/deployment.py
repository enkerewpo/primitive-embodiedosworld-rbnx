"""Write the Robonix deployment of a simulated robot: manifest, body, URDF and the settings of its services.

uv run --project ../EmbodiedOSWorld --with pyyaml tools/deployment.py <robot> <folder> [--lidar mid360]

Joints, tool, cameras, gripper, outline and table are read from the simulation, so a change of robot or lidar there
needs nothing but another run of this script. An arm stands at the worktable of examples/ros2/table.episode.json.
"""
import argparse
import json
from pathlib import Path
import re
import shutil

import mujoco as mj
import numpy as np
import yaml

import embodiedosworld
from embodiedosworld.episodes.episode import load_episode, scene_options
from embodiedosworld.robots import ROBOTS
from embodiedosworld.sensors import LIDARS
from embodiedosworld.simulation import Simulation
from embodiedosworld.urdf import describe

HERE = Path(__file__).resolve().parents[1]
WORLD = Path(embodiedosworld.__file__).resolve().parents[2]
CATALOG = {  # maker and model as in the robot catalog of Robonix, and the full name
    "panda": ("franka", "panda", "Franka Panda"), "ur5e": ("universal_robots", "ur5e", "Universal Robots UR5e"),
    "gen3": ("kinova", "gen3", "Kinova Gen3"), "xarm7": ("ufactory", "xarm7", "UFACTORY xArm7"),
    "piper": ("agilex", "piper", "AgileX PiPER"), "tiago": ("pal_robotics", "tiago", "PAL TIAGo"),
    "go2": ("unitree", "go2", "Unitree Go2"),
    "go2_piper": ("unitree", "go2_with_piper", "Unitree Go2 with AgileX PiPER")}
# The arm folded for driving, if its posture home reaches out
DRIVE = {"tiago": [2.67, .97, -1.46, 2.18, 1.03, -1.10, .15]}
PACKAGE = "https://github.com/enkerewpo/primitive-embodiedosworld-rbnx"
SERVICE = "https://github.com/syswonder/service-{}-rbnx"
CAPABILITIES = {
    "chassis": {"primitive/chassis/move": "Go a short way or turn, without a map.",
                "primitive/chassis/odom": "Odometry of the base.", "primitive/chassis/twist_in": "Velocity commands."},
    "lidar": {"primitive/lidar/snapshot": "One laser scan."},
    "camera": {"primitive/camera/snapshot": "A picture.", "primitive/camera/depth_snapshot": "A depth picture."},
    "arm": {"primitive/arm/joint_states": "Measured joints.",
            "primitive/arm/end_pose": "Measured pose of the tool in base_link."},
    "gripper": {"primitive/gripper/open": "Open the fingers.",
                "primitive/gripper/grip": "Close the fingers until they hold something.",
                "primitive/gripper/move": "Set the width between the fingers.",
                "primitive/gripper/state": "Width, and whether something is held."},
    "nav2": {"service/navigation/navigate": "Go to a place in the map frame.",
             "service/navigation/navigate/status": "Report how the way goes.",
             "service/navigation/navigate/cancel": "Stop."},
    "arm_manipulation": {"service/arm_manipulation/move_to_named": "Move the arm to a named posture.",
                         "service/arm_manipulation/move_to_pose": "Move the tool to a pose in base_link.",
                         "service/arm_manipulation/status": "Report how the motion goes."}}


def rounded(values, digits=3):
    return (np.round(np.asarray(values, float), digits)+0.).tolist()


def exports(provider, kind=None):
    return [dict(provider_id=provider, capabilities=[
        dict(path=f"robonix/{path}", description=text) for path, text in CAPABILITIES[kind or provider].items()])]


def entry(name, url, config=None, **more):
    return dict(name=name, url=url, branch="main", **more, **(dict(config=config) if config else {}))


def device(name, kind=None, **config):
    return entry(name, PACKAGE, config, manifest=f"package_manifest.{kind or name}.yaml")


class Robot:
    """What a deployment has to know, in the frame base_link."""

    def __init__(self, sim, name):
        self.sim, self.name = sim, name
        m, self.root = sim.model, sim.model.body(sim.robot.base).id
        self.parts = [b for b in range(m.nbody) if m.body_rootid[b] == m.body_rootid[self.root]]
        # The camera that sees the scene comes first, as services take the first one that offers its topics.
        self.cameras = [n for n, c in sorted(sim.cameras.items(), key=lambda item: item[0] == "wrist") if (n == "external" and not sim.base)
                        or m.cam_bodyid[m.camera(c.name).id] in self.parts]

    def boxes(self, wanted):
        """Name, low and high corner of every solid shape of which `wanted` approves."""
        m, d = self.sim.model, self.sim.data
        turn, at = d.xmat[self.root].reshape(3, 3), d.xpos[self.root]
        signs = np.array(np.meshgrid(*[[-1, 1]]*3)).reshape(3, -1).T
        for g in range(m.ngeom):
            if (m.geom_contype[g] or m.geom_conaffinity[g]) and wanted(g):
                corners = m.geom_aabb[g, :3]+signs*m.geom_aabb[g, 3:]
                corners = (corners @ d.geom_xmat[g].reshape(3, 3).T+d.geom_xpos[g]-at) @ turn
                yield m.geom(g).name, corners.min(0), corners.max(0)

    def outline(self):
        boxes = list(self.boxes(lambda g: self.sim.model.geom_bodyid[g] in self.parts))
        return np.min([low for _, low, _ in boxes], 0), np.max([high for *_, high in boxes], 0)

    def bend(self, joints):
        m, d = self.sim.model, self.sim.data
        for joint, angle in zip(self.sim.robot.joints, joints):
            d.qpos[m.joint(joint).qposadr[0]] = angle
        mj.mj_forward(m, d)

    def posture(self, joints):
        self.bend(joints)
        position, (w, x, y, z) = self.sim.in_base(*self.sim.arm.get_tcp_pose())
        return dict(joints_rad=rounded(joints, 6), pose=dict(
            frame_id="base_link", position_m=rounded(position, 4), quaternion_xyzw=rounded([x, y, z, w], 5)))

    def wrist(self):
        """Pose of the wrist camera at the tool, for the arm service."""
        camera, tool = self.sim.cameras["wrist"], np.eye(4)
        position, quaternion = self.sim.in_base(*self.sim.arm.get_tcp_pose())
        matrix = np.empty(9)
        mj.mju_quat2Mat(matrix, quaternion)
        tool[:3, :3], tool[:3, 3] = matrix.reshape(3, 3), position
        return {"format": "rgbd-extrinsics-v1", "accepted": True, "frame_id": "base_link", "camera_mount": "wrist",
                "units": dict(robot="m", pixel="px"), "intrinsics": rounded(camera.K, 8),
                "T_tool_camera": rounded(np.linalg.inv(tool) @ np.reshape(camera.T_base_camera, (4, 4)), 6),
                "maximum_error_m": .001}


def manifest(robot, lidar, tables):
    sim, (maker, model, title) = robot.sim, CATALOG[robot.name]
    devices, services, tags = [], [], ["robot", "deploy", "simulation", "embodiedosworld", robot.name]
    if sim.base:
        devices += [device("chassis"), device("lidar"), device("imu")]
    for i, camera in enumerate(robot.cameras):
        more = dict(streams=False) if i else {}
        devices.append(device(f"{camera}_camera", "camera", camera=camera, **more))
    if sim.arm:
        devices += [device("arm"), device("gripper", max_width_m=round(float(sim.gripper.max_width), 4)),
                    device("robot_description", **(dict(surroundings=tables) if tables else {}))]
    if sim.base:
        sensors = dict(lidar2d="lidar", odom="chassis")
        config = dict(algo="slam_toolbox", use_sim_time=True, sensor_providers=sensors)
        if lidar != "16-ring":
            config.update(algo="rtabmap", occupancy_sources=["lidar"], params_file="config/rtabmap_params.yaml",
                          sensor_providers=dict(lidar3d="lidar", rgb="head_camera", depth="head_camera",
                                                odom="chassis"))
        services.append(entry("mapping", SERVICE.format("map"), config))
        services.append(entry("nav2", SERVICE.format("navigation"), dict(
            params_file="config/nav2_params.yaml", bt_xml_file="config/navigate.xml", use_sim_time=True,
            action_wait_s=120, dynamic_speed=dict(max_linear_speed_mps=.5, default_percentage=100),
            provider_ids=dict(map="mapping", odom="chassis", scan="lidar", depth="head_camera"))))
        tags += ["mapping", "navigation"]
    if sim.arm:
        services.append(entry("arm_manipulation", SERVICE.format("arm-manipulation"), dict(
            arm_provider_id="arm", robot_description_provider_id="robot_description",
            workcell_path="config/workcell.yaml")))
        tags.append("manipulation")
    return dict(
        manifestVersion=1, name=f"embodiedosworld-{robot.name.replace('_', '-')}",
        catalog=dict(name=f"robonix.robot.{maker}.{model}_embodiedosworld", version="0.1.0",
                     description=f"{title} simulated in EmbodiedOSWorld.", license="Apache-2.0", tags=tags,
                     maintainers=["enkerewpo <enkerewpo@users.noreply.github.com>"]),
        env=dict(ROS_DOMAIN_ID="42", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"),
        system=dict(
            atlas=dict(listen="127.0.0.1:50051"), soma=dict(robot_yaml="soma.yaml"), chronos={},
            executor=dict(listen="127.0.0.1:50062"),
            pilot=dict(listen="127.0.0.1:50071", vlm=dict(
                upstream="${VLM_BASE_URL}", api_key="${VLM_API_KEY}", model="${VLM_MODEL}")),
            liaison=dict(listen="127.0.0.1:50081")),
        primitive=devices, service=services)


def soma(robot, footprint, size):
    sim, title = robot.sim, CATALOG[robot.name][2]
    legs = robot.name.startswith("go2")
    family = ("mobile_manipulator" if sim.arm else "quadruped" if legs else "mobile_base") if sim.base else "manipulator"
    whole, parts, can = [], [], []
    if sim.base:
        whole += exports("nav2")
        parts += [dict(id="base", type="mobile_base", urdf_link="base_link", exports=exports("chassis")),
                  dict(id="lidar", type="lidar_2d", urdf_link="base_link", exports=exports("lidar"))]
        can.append("Map a building and go to places in it.")
    for camera in robot.cameras:
        link = "base_link" if camera == "external" else f"{sim.cameras[camera].name}_optical_frame"
        parts.append(dict(id=f"{camera}_camera", type="rgbd_camera", urdf_link=link,
                          exports=exports(f"{camera}_camera", "camera")))
    if sim.arm:
        whole += exports("arm_manipulation")
        hand = sim.model.body(sim.model.joint(sim.robot.joints[-1]).bodyid[0]).name
        parts += [dict(id="arm", type="arm", urdf_link=hand, exports=exports("arm")),
                  dict(id="gripper", type="gripper", urdf_link="tcp", exports=exports("gripper"))]
        can.append("Move the arm along planned paths, and grip small things.")
    body = dict(id=f"eow_{robot.name}", display_name=f"{title} in EmbodiedOSWorld", family=family,
                root_part=parts[0]["id"] if sim.base else "arm")
    if sim.base:
        body.update(dimensions=dict(zip(("length_m", "width_m", "height_m"), rounded(size, 2))),
                    footprint=dict(base_frame="base_link", points=footprint),
                    passable_door_width_m=round(float(size[1])+.2, 2))
    body.update(mass_kg=round(float(sum(sim.model.body_mass[robot.parts])), 1), exports=whole, components=parts)
    return dict(urdf=dict(path=f"./{robot.name}.urdf", root_link="base_link", model_name=robot.name), robot=body,
                description=dict(
                    summary=f"A simulated {title}.", can_do=can+["Take pictures."],
                    cannot_do=([] if sim.arm else ["Grip things."])+([] if sim.base else ["Leave its table."])
                    or ["Climb stairs."]))


def save(path, value, comment=""):
    text = json.dumps(value, indent=2) if path.suffix == ".json" else comment+yaml.safe_dump(
        value, sort_keys=False, default_flow_style=None, width=110)
    path.write_text(text.rstrip()+"\n", encoding="utf-8")


def write(robot, folder, lidar):
    sim, templates, config = robot.sim, HERE/"deployments/library/config", folder/"config"
    config.mkdir(parents=True, exist_ok=True)
    (folder/f"{robot.name}.urdf").write_text(describe(sim)[0]+"\n", encoding="utf-8")
    made = "# Written by tools/deployment.py from the simulation.\n"
    tables, footprint, size = [], [], (0, 0, 0)
    for name, low, high in () if sim.base else robot.boxes(lambda g: sim.model.geom(g).name in ("table", "bench")):
        tables.append(dict(name=name, center_m=rounded((low+high)/2), size_m=rounded(high-low)))
        if name == "table":
            space = dict(min=rounded([*low[:2], high[2]+.01]), max=rounded([*high[:2], high[2]+.75]))
    if sim.arm:
        postures, home = {"home": "ready"}, robot.posture(sim.robot.home)
        save(config/"home.json", home)
        save(config/"camera.json", robot.wrist())
        save(config/"places.json", {})
        if robot.name in DRIVE:
            postures["drive"] = dict(robot.posture(DRIVE[robot.name]), motion_mode="joints")
        if sim.base:
            reach = .9 if robot.name == "tiago" else .6
            space = dict(min=[-reach, -reach, -.3 if robot.name != "tiago" else .05], max=[reach, reach, 1.6*reach])
        save(config/"workcell.yaml", dict(
            frame_id="base_link", motion_backend="model_trajectory", calibration_path="config/camera.json",
            ready_pose_path="config/home.json", place_locations_path="config/places.json", named_poses=postures,
            workspace_m=space, maximum_speed_scale=1., motion_timeout_s=120, planning_timeout_s=10,
            position_tolerance_m=.008, orientation_tolerance_deg=3, joint_tolerance_rad=.02), made)
    if sim.base:
        low, high = robot.outline()
        size = high-low
        (a, b), (c, d) = low[:2]-.02, high[:2]+.02  # the costmap has cells of 5 cm
        footprint = rounded([[c, b], [c, d], [a, d], [a, b]], 2)
        text = (templates/"nav2_params.yaml").read_text(encoding="utf-8")
        (config/"nav2_params.yaml").write_text(
            re.sub(r'footprint: "\[.*\]"', f'footprint: "{footprint}"', text), encoding="utf-8")
        shutil.copy(templates/"navigate.xml", config)
        if lidar != "16-ring":
            text = (templates/"rtabmap_params.yaml").read_text(encoding="utf-8")
            for key, value in zip(("Length", "Width", "Height"), size):
                text = re.sub(rf"(Grid/Footprint{key}:) .*", rf"\1 {value:.2f}", text)
            (config/"rtabmap_params.yaml").write_text(text, encoding="utf-8")
    save(folder/"robonix_manifest.yaml", manifest(robot, lidar, tables), made)
    save(folder/"soma.yaml", soma(robot, footprint, size), made)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("robot", choices=ROBOTS)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--lidar", choices=LIDARS, default="16-ring", help="as in the episode")
    args = parser.parse_args()
    options = {} if ROBOTS[args.robot].mobile else scene_options(load_episode(WORLD/"examples/ros2/table.episode.json"))
    with Simulation(args.robot, **options) as sim:
        write(Robot(sim, args.robot), args.folder, args.lidar)


if __name__ == "__main__":
    main()
