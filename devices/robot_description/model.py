"""The model that a motion planner needs: robot, limits, contacts that are fine, and what stands around the robot."""
from itertools import product
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

PRECISE = .0005     # m; deeper contacts count


def surround(urdf, boxes):
    """Add fixed boxes, such as the table, to the description. Positions are in the root frame."""
    robot = ET.fromstring(urdf)
    root = ({link.get("name") for link in robot.findall("link")}
            - {joint.find("child").get("link") for joint in robot.findall("joint")}).pop()
    for box in boxes:
        link = ET.SubElement(robot, "link", name=box["name"])
        for use in ("visual", "collision"):
            shape = ET.SubElement(link, use, name=box["name"])
            size = " ".join(f"{v:g}" for v in box["size_m"])
            ET.SubElement(ET.SubElement(shape, "geometry"), "box", size=size)
        joint = ET.SubElement(robot, "joint", name=f"{box['name']}_joint", type="fixed")
        ET.SubElement(joint, "parent", link=root)
        ET.SubElement(joint, "child", link=box["name"])
        ET.SubElement(joint, "origin", xyz=" ".join(f"{v:g}" for v in box["center_m"]), rpy="0 0 0")
    return ET.tostring(robot, encoding="unicode")


def bound(urdf):
    """Planners read the range of every joint, so one that turns without end gets a full turn both ways."""
    robot = ET.fromstring(urdf)
    for joint in robot.iter("joint"):
        if joint.get("type") == "continuous":
            joint.set("type", "revolute")
            limit = joint.find("limit")
            (ET.SubElement(joint, "limit", effort="1000", velocity="10") if limit is None else limit).attrib.update(
                lower=f"{-2*np.pi:.6f}", upper=f"{2*np.pi:.6f}")
    return ET.tostring(robot, encoding="unicode")


def touching(model, data):
    mujoco.mj_forward(model, data)
    return {tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name)))
            for c in data.contact if c.dist < -PRECISE}


def describe(urdf, srdf, joints, names, *, tool_frame, boxes, speed, acceleration):
    """`joints` holds the present position of every joint, and `names` the joints that the planner moves.

    The collision shapes are a little larger than the robot, so neighbors overlap where the robot itself does not. The
    SRDF text names the links that never touch. Two parts may also touch if they do so now. Nothing may touch the
    surroundings.
    """
    xml = surround(bound(urdf), boxes)
    spec = mujoco.MjSpec.from_string(xml)
    spec.body(tool_frame).add_site(name="tool")  # The planner adds one too, which keeps this frame from merging away.
    model = spec.compile()
    data = mujoco.MjData(model)
    for name, value in joints.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    present = data.qpos.copy()
    allowed, shapes = touching(model, data), {}
    for link in ET.fromstring(urdf).iter("link"):
        shapes[link.get("name")] = [shape.get("name") for use in ("visual", "collision") for shape in link.iter(use)]
    known = {model.geom(i).name for i in range(model.ngeom)}
    for pair in ET.fromstring(srdf).iter("disable_collisions"):
        allowed |= {tuple(sorted(both)) for both in product(shapes[pair.get("link1")], shapes[pair.get("link2")])
                    if known.issuperset(both)}
    around = {f"{box['name']}_{use}" for box in boxes for use in ("collision", "visual")}
    return dict(format="urdf", xml=xml, collision_model_complete=True, joint_names=list(names), tip_link=tool_frame,
                tool_offset_m=[0, 0, 0], velocity_limits=[speed]*len(names),
                acceleration_limits=[acceleration]*len(names), qpos=present.tolist(),
                allowed_contacts=[list(p) for p in sorted(allowed) if not around & set(p)])
