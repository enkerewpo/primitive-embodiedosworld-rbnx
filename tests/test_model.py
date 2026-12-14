"""Run the planner's checks on a small arm. The description must load the way the arm manipulation service loads it."""
import mujoco
import numpy as np

from devices.robot_description.model import describe

ARM = """<robot name="two">
  <link name="base_link"><collision name="base_link"><geometry><box size=".2 .2 .2"/></geometry></collision></link>
  <link name="upper"><inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision name="upper"><origin xyz="0 0 .2"/><geometry><box size=".05 .05 .4"/></geometry></collision></link>
  <link name="lower"><inertial><mass value="1"/><inertia ixx=".1" iyy=".1" izz=".1" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision name="lower"><origin xyz="0 0 .15"/><geometry><box size=".04 .04 .3"/></geometry></collision></link>
  <link name="tcp"/>
  <joint name="shoulder" type="revolute"><parent link="base_link"/><child link="upper"/><origin xyz="0 0 .1"/>
    <axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="1" velocity="1"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="lower"/><origin xyz="0 0 .4"/>
    <axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
  <joint name="tool" type="fixed"><parent link="lower"/><child link="tcp"/><origin xyz="0 0 .3"/></joint>
</robot>"""

APART = '<robot name="two"><disable_collisions link1="base_link" link2="upper" reason="Never"/></robot>'


def test_the_planner_sees_the_table_and_nothing_else():
    d = describe(ARM, APART, dict(shoulder=.1, elbow=.2), ["shoulder", "elbow"], tool_frame="tcp", speed=1., acceleration=2.,
                 boxes=[dict(name="table", center_m=[.5, 0, .1], size_m=[.4, .4, .1])])
    spec = mujoco.MjSpec.from_string(d["xml"])
    spec.body(d["tip_link"]).add_site(name="planning_tcp")
    model = spec.compile()
    data = mujoco.MjData(model)
    assert np.allclose(d["qpos"], [.1, .2]) and model.nq == 2
    allowed = {tuple(sorted(pair)) for pair in d["allowed_contacts"]}
    names = {model.geom(i).name for i in range(model.ngeom)}
    assert {name for pair in allowed for name in pair} <= names and not any("table" in n for p in allowed for n in p)

    def hits(q):
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        pairs = {tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name)))
                 for c in data.contact if c.dist < -.0005}
        return pairs-allowed

    assert not hits(d["qpos"])
    assert any("table" in name for pair in hits([1.4, .6]) for name in pair)


def test_a_joint_without_limits_gets_a_range():
    endless = ARM.replace('name="elbow" type="revolute"', 'name="elbow" type="continuous"').replace(
        '<limit lower="-2" upper="2" effort="1" velocity="1"/>', "")
    d = describe(endless, APART, dict(shoulder=0., elbow=3.), ["shoulder", "elbow"], tool_frame="tcp", speed=1.,
                 acceleration=2., boxes=[])
    assert np.allclose(mujoco.MjSpec.from_string(d["xml"]).compile().joint("elbow").range, [-2*np.pi, 2*np.pi], atol=1e-5)
