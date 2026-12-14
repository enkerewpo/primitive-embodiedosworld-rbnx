# primitive-embodiedosworld-rbnx

**English** | [简体中文](README.zh-CN.md)

The robots of [EmbodiedOSWorld](https://embodiedos.world/) as [Robonix](https://github.com/syswonder/robonix) primitives: base, lidar, IMU, GNSS, cameras, arm, gripper and robot description.

With this package, the mapping, navigation and arm manipulation services of Robonix run against a simulated robot. Their source stays as it is. A service that works here sees the same contracts on a real robot.

```text
Robonix services     mapping, navigation, arm manipulation, yours
        | contracts (ROS 2, gRPC, MCP)
this package         one provider for each device
        | ROS 2 topics and actions
EmbodiedOSWorld      ROS 2 bridge, simulation, recording and score
```

EmbodiedOSWorld knows nothing of Robonix. Everything that ties the two together is in this repository. The website has [measured runs and RViz recordings](https://embodiedos.world/robonix-services.html) and explains [how to set up an arm, a dog or a base](https://embodiedos.world/robonix-robots.html).

## Before you start

You need Linux with Docker, [`uv`](https://docs.astral.sh/uv/) and the `dev` branch of [Robonix](https://github.com/syswonder/robonix/tree/dev#command-line). The release 1.1.0 is too old. Put the other two repositories next to each other.

```sh
git clone --recursive -b dev https://github.com/syswonder/robonix.git
(cd robonix && make install)
git clone https://github.com/enkerewpo/EmbodiedOSWorld.git
git clone https://github.com/enkerewpo/primitive-embodiedosworld-rbnx.git
(cd EmbodiedOSWorld && uv sync)
cd primitive-embodiedosworld-rbnx
export ROS_DOMAIN_ID=42
export VLM_BASE_URL=http://127.0.0.1:9/v1 VLM_API_KEY=none VLM_MODEL=none
```

Robonix does not start without the address of a model. The examples need no model, so the three `VLM_` variables can hold anything until you give orders in words. Set all four variables in every terminal.

Behind a slow connection, set `PIP_INDEX_URL` to a mirror near you, and `EOW_ROS_IMAGE` to a local ROS 2 Humble image.

## Drive through a library

TIAGo starts in the lobby of a library that it does not know. The mapping service draws the map while the navigation service drives.

**1. Build once.**

```sh
(cd deployments/library && rbnx build -f robonix_manifest.yaml)
```

**2. Start the simulation** in a first terminal. The names after the episode are cameras to add.

```sh
sim/start.sh ../EmbodiedOSWorld/examples/ros2/library.episode.json head_camera
```

**3. Start Robonix** in a second terminal, once the first one says that the robot is ready.

```sh
cd deployments/library && rbnx boot -f robonix_manifest.yaml
```

**4. Drive** from a third terminal. `places.json` holds names with x, y and heading on the map, which begins where the robot started.

```sh
scripts/python.sh /package/tools/visit.py /package/deployments/library/places.json out
```

The directory `out` then has the times, the poses and `map.png`. Press Ctrl-C in the second terminal and then in the first. The recording, with a video and the score, is in `runs/`.

The same deployment also works outdoors. Start `street.episode.json` in step 2 with `EOW_POINTS=false` before the command, and use `street.json` in step 4.

## Tidy a table

A Panda arm stands at a table with two blocks, a mug and a basket. The steps are the same with `table.episode.json`, the cameras `external wrist` and `deployments/table`.

`tools/reach.py` sends the arm to random poses and measures where it arrives:

```sh
scripts/python.sh /package/tools/reach.py reach.json 20 .3 -.35 .15 .62 .35 .5
```

### Let the Executor run Python

A plan can contain steps in Python, and the variables stay between them. [`tidy/plan.json`](deployments/table/tidy/plan.json) finds the blocks with the camera, puts both into the basket and looks again. Any model behind Pilot can write such a plan. This one was written by hand, so that you can run it without a model.

This part needs the Robonix branch of [pull request 378](https://github.com/syswonder/robonix/pull/378), which adds `run_python` to the Executor. Its steps run in an environment of your choice, named by `ROBONIX_EXECUTOR_PYTHON`. It has to contain `robonix_api`, [`code_tools`](https://github.com/syswonder/skill-code_tools-rbnx), `rbnx-build/codegen/proto_gen`, `rbnx-build/codegen/robonix_mcp_types` and `tools`.

```sh
python tools/run_plan.py deployments/table/tidy/plan.json tidy.json
```

`deployments/library/round/plan.json` does the same with a drive: it folds the arm, visits three places and puts a picture from each on one sheet.

## Devices

| Device | Manifest | Capabilities | Topics of the bridge |
| --- | --- | --- | --- |
| Base | `package_manifest.chassis.yaml` | `chassis/move`, `odom`, `twist_in` | `/odom`, `/cmd_vel` |
| Lidar | `package_manifest.lidar.yaml` | `lidar/lidar`, `lidar3d`, `snapshot` | `/scan`, `/points` |
| IMU | `package_manifest.imu.yaml` | `imu/imu` | `/imu/data` |
| GNSS | `package_manifest.gnss.yaml` | `gnss/fix` | `/gnss/fix` |
| Camera | `package_manifest.camera.yaml` | `camera/rgb`, `depth`, `intrinsics`, `extrinsics`, `snapshot`, `depth_snapshot` | `/camera/<name>/…` |
| Arm | `package_manifest.arm.yaml` | `arm/joint_states`, `end_pose`, `joint_command`, `state_snapshot`, `execute_trajectory`, `trajectory_status`, `stop_motion`, `arm_capabilities` | `/arm_controller/…` |
| Gripper | `package_manifest.gripper.yaml` | `gripper/info`, `move`, `grip`, `open`, `stop`, `state` | `/gripper_controller/…` |
| Robot description | `package_manifest.robot_description.yaml` | `robot_description/model` | `/robot_description`, `/robot_description_semantic` |

All capabilities are below `robonix/primitive/`. [`config.spec`](config.spec) describes every setting. Most devices need none.

## Use your own service

Write the devices that your service needs into the manifest of your deployment, and your service after them. This is enough for a service that drives with a laser:

```yaml
primitive:
  - name: chassis
    url: https://github.com/enkerewpo/primitive-embodiedosworld-rbnx
    branch: main
    manifest: package_manifest.chassis.yaml
  - name: lidar
    url: https://github.com/enkerewpo/primitive-embodiedosworld-rbnx
    branch: main
    manifest: package_manifest.lidar.yaml

service:
  - name: my_navigation
    url: https://github.com/you/my-navigation-rbnx
    branch: main
    config:
      use_sim_time: true
```

Four things decide whether a service works here.

1. **Time.** The simulation publishes `/clock`. Set `use_sim_time: true` in every ROS 2 node that compares times.
2. **Domain.** The simulation, Robonix and your tools need the same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`.
3. **Frames.** `odom`, `base_footprint` and `base_link` come from the simulation, and so do the frames of the sensors. The frame `map` belongs to your mapping service.
4. **One camera for the topics.** A service that looks for a camera takes the first that offers its topics. Set `streams: false` on all others.

`deployments/library/config/nav2_params.yaml` holds the settings of Nav2 for TIAGo, and `config/workcell.yaml` those of the arm service. Copy them if your robot differs, and change the outline and the limits.

## Watch it in RViz

`sim/rviz.sh map` shows the map and the global costmap, `sim/rviz.sh robot` the local costmap around the robot, `sim/rviz.sh cloud` the points of the 3D lidar, and `sim/rviz.sh tf` its frames. Add the name of the robot if it is not `tiago`, as in `sim/rviz.sh robot go2`.

## Another robot or scene

All robots share this repository and its device packages. Each has a folder of settings in `deployments`:

| Robot | Name | Deployment | Services |
| --- | --- | --- | --- |
| PAL TIAGo | `tiago` | [`deployments/library`](deployments/library) | Mapping, navigation, arm |
| Unitree Go2 | `go2` | [`deployments/go2`](deployments/go2) | Mapping, navigation |
| Unitree Go2 + AgileX PiPER | `go2_piper` | [`deployments/go2_piper`](deployments/go2_piper) | Mapping, navigation, arm |
| Franka Panda | `panda` | [`deployments/table`](deployments/table) | Arm |
| Universal Robots UR5e | `ur5e` | [`deployments/ur5e`](deployments/ur5e) | Arm |
| Kinova Gen3 | `gen3` | [`deployments/gen3`](deployments/gen3) | Arm |
| UFACTORY xArm7 | `xarm7` | [`deployments/xarm7`](deployments/xarm7) | Arm |
| AgileX PiPER | `piper` | [`deployments/piper`](deployments/piper) | Arm |

`EOW_ROBOT` takes the place of the robot in an episode. This starts the UR5e at the table:

```sh
EOW_ROBOT=ur5e sim/start.sh ../EmbodiedOSWorld/examples/ros2/table.episode.json external wrist
```

`tools/deployment.py` writes a deployment from the simulation, for another robot, another lidar or a robot of your own. The folder has the form of every robot in the [Robonix catalog](https://packages.robonix.ai/robots/), with a `catalog` entry in its manifest:

```sh
uv run --project ../EmbodiedOSWorld --with pyyaml tools/deployment.py go2 deployments/my_go2 --lidar mid360
```

`robonix_manifest.mid360.yaml` in `deployments/library` runs TIAGo with a Livox Mid-360, and RTAB-Map with visual loop closure. [Set up a robot for Robonix](https://embodiedos.world/robonix-robots.html) explains every file.

An [episode file](https://embodiedos.world/recording) names the robot and the scene. Copy one from `EmbodiedOSWorld/examples/ros2/`, change `robot` and `scene`, and give its path to `sim/start.sh`. The devices learn the joints, the cameras and the limits from the simulation. Robots with legs take velocity commands too.

| Variable of `sim/start.sh` | Meaning |
| --- | --- |
| `EOW_HOME` | Where EmbodiedOSWorld is, if it is not next to this repository |
| `EOW_ADDRESS` | `host:port` of an `eow serve` that runs elsewhere. It listens on its own machine only, so reach it through a tunnel such as `ssh -L` |
| `EOW_RENDERER` | `classic` renders the cameras without a graphics card, with plainer pictures |
| `EOW_ROBOT`, `EOW_LIDAR` | Robot and 3D lidar (`16-ring` or `mid360`) in place of those in the episode |
| `EOW_RATE` | Simulated seconds for each real second, at most. The default is 1 |
| `EOW_POINTS` | `false` leaves out the 3D lidar, which is slow in a large outdoor scene |
| `EOW_RUNS` | Where the recordings go |

## When something does not work

| You see | Reason |
| --- | --- |
| A device waits and then fails | The simulation is not up, or `ROS_DOMAIN_ID` differs. `ros2 topic echo /clock` has to move |
| `extrapolation into the future` | A node runs on real time. Set `use_sim_time` |
| `failed to create plan` | The goal is in a part of the map that the robot has not seen. Go there in steps |
| `unsupported or infeasible target` | The arm cannot reach the pose without touching itself or the surroundings |
| `different timestamps` from `get_rgbd` | A new picture came in between. Try again, or raise `camera_ticks` in the episode |
| A street takes long to load | Boot Robonix after the simulation says that the robot is ready |

## What is missing

The outdoor localization and navigation services of Robonix ask for contracts that are not in its main branch yet, such as the state of an RTK receiver. They do not run on this package. Outdoors, use the mapping and navigation services as above.

## Tests

```sh
uv run --with pytest --with numpy --with scipy --with mujoco==3.17.0 python -m pytest tests
```

[Apache License 2.0](LICENSE)
