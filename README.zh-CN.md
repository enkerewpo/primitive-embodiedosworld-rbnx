# primitive-embodiedosworld-rbnx

[English](README.md) | **简体中文**

本软件包将 [EmbodiedOSWorld](https://embodiedos.world/zh/) 的仿真机器人封装为 [Robonix](https://github.com/syswonder/robonix) 原语，覆盖底盘、激光雷达、IMU、GNSS、相机、机械臂、夹爪和机器人描述。

借助本软件包，Robonix 的建图、导航和机械臂服务可直接在仿真机器人上运行，无需修改服务源码。服务所见的能力约定与真实机器人相同。

```text
Robonix 服务         建图、导航、机械臂、自定义服务
        | 能力约定（ROS 2、gRPC、MCP）
本软件包             每个设备对应一个提供方
        | ROS 2 话题与动作
EmbodiedOSWorld      ROS 2 桥接、仿真、记录与评分
```

EmbodiedOSWorld 不依赖 Robonix，二者之间的适配代码全部位于本仓库。各项服务在图书馆、街道和桌面场景中的[实测结果](https://embodiedos.world/zh/robonix-services.html)见官网。

## 环境要求

需要安装 Docker 的 Linux 系统、[`uv`](https://docs.astral.sh/uv/)，以及 [Robonix](https://github.com/syswonder/robonix/tree/dev#command-line) 的 `dev` 分支。1.1.0 发布版缺少所需组件，无法使用。其余两个仓库应置于同一目录下。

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

Robonix 启动时要求提供模型地址。示例不使用模型，在需要以自然语言下达任务之前，三个 `VLM_` 变量可填写任意值。各终端均须设置上述四个变量。

网络较慢时，可将 `PIP_INDEX_URL` 设为就近镜像，将 `EOW_ROS_IMAGE` 设为本地的 ROS 2 Humble 镜像。

## 示例一：图书馆建图与导航

TIAGo 从图书馆大厅出发，事先没有地图。导航服务控制机器人行驶，建图服务同步构建地图。

**1. 构建**（仅需一次）

```sh
(cd deployments/library && rbnx build -f robonix_manifest.yaml)
```

**2. 启动仿真**（第一个终端）。任务文件之后的参数为需要额外启用的相机。

```sh
sim/start.sh ../EmbodiedOSWorld/examples/ros2/library.episode.json head_camera
```

**3. 启动 Robonix**（第二个终端）。需等待第一个终端提示机器人已就绪。

```sh
cd deployments/library && rbnx boot -f robonix_manifest.yaml
```

**4. 执行导航**（第三个终端）。`places.json` 记录各地点在地图中的 x、y 坐标和朝向，地图原点为机器人的起始位置。

```sh
scripts/python.sh /package/tools/visit.py /package/deployments/library/places.json out
```

执行结束后，`out` 目录包含各段耗时、位姿和 `map.png`。依次在第二个和第一个终端按 Ctrl-C 退出。仿真记录位于 `runs/`，包含视频和评分结果。

同一部署也可用于室外场景：第 2 步改用 `street.episode.json`，并在命令前设置 `EOW_POINTS=false`；第 4 步改用 `street.json`。

## 示例二：桌面整理

Panda 机械臂前的桌面上有两个积木、一个杯子和一个篮子。步骤同上，任务文件为 `table.episode.json`，相机为 `external wrist`，部署目录为 `deployments/table`。

`tools/reach.py` 令机械臂运动至一组随机位姿，并测量到位误差：

```sh
scripts/python.sh /package/tools/reach.py reach.json 20 .3 -.35 .15 .62 .35 .5
```

### 由 Executor 执行 Python

RTDL 方案可包含 Python 步骤，变量在步骤之间保留。[`tidy/plan.json`](deployments/table/tidy/plan.json) 先通过相机定位积木，再将两个积木放入篮子，最后重新观察并核对结果。此类方案可由 Pilot 连接的任意模型生成。本示例为人工编写，无需模型即可运行。

该功能依赖 Robonix 的[第 378 号 PR](https://github.com/syswonder/robonix/pull/378)，该 PR 为 Executor 增加了 `run_python`。Python 步骤的运行环境由 `ROBONIX_EXECUTOR_PYTHON` 指定，其中须包含 `robonix_api`、[`code_tools`](https://github.com/syswonder/skill-code_tools-rbnx)、`rbnx-build/codegen/proto_gen`、`rbnx-build/codegen/robonix_mcp_types` 和 `tools`。

```sh
python tools/run_plan.py deployments/table/tidy/plan.json tidy.json
```

`deployments/library/round/plan.json` 为导航示例：收拢机械臂，依次前往三个地点并拍照，最后将照片合并为一张图片。

## 设备

| 设备 | 清单 | 能力 | 对应的桥接话题 |
| --- | --- | --- | --- |
| 底盘 | `package_manifest.chassis.yaml` | `chassis/move`、`odom`、`twist_in` | `/odom`、`/cmd_vel` |
| 激光雷达 | `package_manifest.lidar.yaml` | `lidar/lidar`、`lidar3d`、`snapshot` | `/scan`、`/points` |
| IMU | `package_manifest.imu.yaml` | `imu/imu` | `/imu/data` |
| GNSS | `package_manifest.gnss.yaml` | `gnss/fix` | `/gnss/fix` |
| 相机 | `package_manifest.camera.yaml` | `camera/rgb`、`depth`、`intrinsics`、`extrinsics`、`snapshot`、`depth_snapshot` | `/camera/<name>/…` |
| 机械臂 | `package_manifest.arm.yaml` | `arm/joint_states`、`end_pose`、`joint_command`、`state_snapshot`、`execute_trajectory`、`trajectory_status`、`stop_motion`、`arm_capabilities` | `/arm_controller/…` |
| 夹爪 | `package_manifest.gripper.yaml` | `gripper/info`、`move`、`grip`、`open`、`stop`、`state` | `/gripper_controller/…` |
| 机器人描述 | `package_manifest.robot_description.yaml` | `robot_description/model` | `/robot_description`、`/robot_description_semantic` |

所有能力均位于 `robonix/primitive/` 命名空间下。全部配置项见 [`config.spec`](config.spec)，多数设备无需配置。

## 接入自定义服务

在部署清单中依次列出服务所需的设备和服务本身。以下为基于激光雷达的导航服务的最小配置：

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

接入时需注意以下四点。

1. **时间**：仿真通过 `/clock` 发布时间。凡涉及时间比较的 ROS 2 节点，均须设置 `use_sim_time: true`。
2. **通信域**：仿真、Robonix 和工具须使用相同的 `ROS_DOMAIN_ID` 与 `RMW_IMPLEMENTATION`。
3. **坐标系**：`odom`、`base_footprint`、`base_link` 及各传感器坐标系由仿真发布，`map` 由建图服务发布。
4. **相机话题**：需要相机的服务会选用第一个提供话题的相机，其余相机应设置 `streams: false`。

`deployments/library/config/nav2_params.yaml` 为 TIAGo 的 Nav2 参数，`config/workcell.yaml` 为机械臂服务的参数。更换机器人时，可复制后修改外形轮廓和运动限制。

## 在 RViz 中查看

`sim/rviz.sh map` 显示地图和全局代价地图，`sim/rviz.sh robot` 显示机器人周围的局部代价地图，`sim/rviz.sh cloud` 显示三维激光雷达点云，`sim/rviz.sh tf` 显示坐标系。机器人不是 `tiago` 时，需在末尾加上名称，例如 `sim/rviz.sh robot go2`。

## 更换机器人或场景

所有机器人共用本仓库及其中的设备软件包，每种机器人在 `deployments` 下有一个配置目录：

| 机器人 | 名称 | 部署目录 | 服务 |
| --- | --- | --- | --- |
| PAL TIAGo | `tiago` | [`deployments/library`](deployments/library) | 建图、导航、机械臂 |
| Unitree Go2 | `go2` | [`deployments/go2`](deployments/go2) | 建图、导航 |
| Unitree Go2 + AgileX PiPER | `go2_piper` | [`deployments/go2_piper`](deployments/go2_piper) | 建图、导航、机械臂 |
| Franka Panda | `panda` | [`deployments/table`](deployments/table) | 机械臂 |
| Universal Robots UR5e | `ur5e` | [`deployments/ur5e`](deployments/ur5e) | 机械臂 |
| Kinova Gen3 | `gen3` | [`deployments/gen3`](deployments/gen3) | 机械臂 |
| UFACTORY xArm7 | `xarm7` | [`deployments/xarm7`](deployments/xarm7) | 机械臂 |
| AgileX PiPER | `piper` | [`deployments/piper`](deployments/piper) | 机械臂 |

`EOW_ROBOT` 用于替换任务文件中的机器人。以下命令启动桌面场景中的 UR5e：

```sh
EOW_ROBOT=ur5e sim/start.sh ../EmbodiedOSWorld/examples/ros2/table.episode.json external wrist
```

`tools/deployment.py` 根据仿真生成部署目录，适用于更换机器人、更换激光雷达或接入自定义机器人。生成的目录与 [Robonix 机器人目录](https://packages.robonix.ai/robots/)中的机器人格式一致，清单中包含 `catalog` 信息：

```sh
uv run --project ../EmbodiedOSWorld --with pyyaml tools/deployment.py go2 deployments/my_go2 --lidar mid360
```

`deployments/library` 中的 `robonix_manifest.mid360.yaml` 用于搭载 Livox Mid-360 的 TIAGo，由 RTAB-Map 建图并进行视觉回环检测。各文件的写法见[为 Robonix 配置机器人本体](https://embodiedos.world/zh/robonix-robots.html)。

机器人和场景由[任务文件](https://embodiedos.world/zh/recording)指定。复制 `EmbodiedOSWorld/examples/ros2/` 中的任务文件，修改 `robot` 和 `scene`，再将其路径传给 `sim/start.sh`。关节、相机和运动限制由仿真提供，无需另行配置。足式机器人同样接受速度指令。

| `sim/start.sh` 的环境变量 | 含义 |
| --- | --- |
| `EOW_HOME` | EmbodiedOSWorld 的路径，仅在两个仓库不在同一目录时需要 |
| `EOW_ADDRESS` | 已在别处运行的 `eow serve` 地址，格式为 `host:port`。该服务仅监听本机，跨机访问须经由 `ssh -L` 等隧道 |
| `EOW_RENDERER` | 设为 `classic` 时不使用显卡渲染相机图像，画面较为简单 |
| `EOW_ROBOT`、`EOW_LIDAR` | 替换任务文件中的机器人和三维激光雷达（`16-ring` 或 `mid360`） |
| `EOW_RATE` | 仿真速度上限，即每秒现实时间对应的仿真秒数，默认为 1 |
| `EOW_POINTS` | 设为 `false` 时关闭三维激光雷达。该传感器在大型室外场景中开销较大 |
| `EOW_RUNS` | 仿真记录的保存目录 |

## 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| 设备等待后启动失败 | 仿真尚未就绪，或 `ROS_DOMAIN_ID` 不一致。可用 `ros2 topic echo /clock` 检查时间是否推进 |
| `extrapolation into the future` | 节点使用了系统时间，应设置 `use_sim_time` |
| `failed to create plan` | 目标位于尚未探明的区域，应分段前往 |
| `unsupported or infeasible target` | 机械臂无法在不发生碰撞的情况下到达目标位姿 |
| `get_rgbd` 报告 `different timestamps` | 读取期间相机产生了新图像，可重试，或增大任务文件中的 `camera_ticks` |
| 街道场景加载时间较长 | 应在仿真提示机器人就绪后再启动 Robonix |

## 尚未支持

Robonix 的室外定位与室外导航服务依赖尚未合入主分支的能力约定（如 RTK 接收机状态），目前无法在本软件包上运行。室外场景可使用上文的建图和导航服务。

## 测试

```sh
uv run --with pytest --with numpy --with scipy --with mujoco==3.17.0 python -m pytest tests
```

[Apache License 2.0](LICENSE)
