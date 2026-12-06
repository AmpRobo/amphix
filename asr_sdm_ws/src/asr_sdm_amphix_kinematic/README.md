# asr_sdm_amphix_kinematic: Kinematic Simulation

[English](#english) · [中文](#中文)

---



## English

Reuses the original ROS 2 kinematic controller (`asr_sdm_control_manager`). `robot_state_publisher` computes link transforms from the original URDF, and a bridge node makes the 21 AmphiX manual-trajectory animated entities follow them. This mode is kinematics only: motion comes from the original controller's kinematic state, and thrust, mass, buoyancy and drag are not solved.

Everything that consumes the robot description is compiled C++: `scene_generator` turns the expanded URDF into the AmphiX `.scn` file and `kinematic_bridge` republishes each `world_ned` link pose at 50 Hz. `xacro` has no C++ implementation, so the Python launch keeps owning the expansion step and hands the resulting URDF to both binaries.

### Prerequisites

1. Ubuntu 24.04 with ROS 2 Jazzy.
2. AmphiX system dependencies. Run `./setup-dev-env.sh` once in the amphix repository root; the build also compiles `amphix_core`, which fails without them.
3. The external workspace `asr_sdm_robo` (not part of this repository):

   ```bash
   git clone https://github.com/AmpRobo/asr_sdm_robo.git ~/asr_sdm_robo
   cd ~/asr_sdm_robo
   ./setup-dev-env.sh --common --ros      # --nvidia is only needed for perception/MPC packages
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install --parallel-workers 2 \
     --packages-up-to asr_sdm asr_sdm_control_manager asr_sdm_teleop
   ```

   Kinematics uses only `asr_sdm` (URDF/Xacro and meshes), `asr_sdm_control_manager` and `asr_sdm_control_msgs`, so this partial build is enough for this mode. `asr_sdm_teleop` is only needed for gamepad control (`teleop:=true`).

### Build

Also needs ROS 2 Jazzy `robot_state_publisher`, `xacro` and `joy`. The commands below run in the `asr_sdm_ws` directory, which is the colcon workspace root:

```bash
source /opt/ros/jazzy/setup.bash
source ~/asr_sdm_robo/install/setup.bash
cd ~/amphix/asr_sdm_ws
colcon build --packages-up-to asr_sdm_amphix_kinematic
source install/setup.bash
```

Before launching, run `ros2 pkg prefix asr_sdm` to confirm it points to the intended model install and not a stale copy.

### Launch

Source the same environment in every terminal and use the same unused ROS domain (80 is an example):

```bash
source /opt/ros/jazzy/setup.bash
source ~/asr_sdm_robo/install/setup.bash
source ~/amphix/asr_sdm_ws/install/setup.bash
export ROS_DOMAIN_ID=80

ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py
```

By default this starts the original control manager, a standalone `robot_state_publisher`, the pose bridge and AmphiX. `publish_control_cmd=false` by default, so no hardware command is sent. The default graphical mode is 1280×900 with low rendering quality, and the initial original-world position is `(0, 0, -0.5)`, i.e. 0.5 m underwater in AmphiX. On a machine without a suitable GPU, use `headless:=true`; it runs the same pose and pressure pipeline with the `amphix_simulator_nogpu` executable, which has no window and no vision sensors.

#### Launch arguments

| Argument | Default | Role |
|---|---|---|
| `headless` | `false` | `true` opens no window but still runs the full pose and pressure pipeline |
| `initial_x` / `initial_y` / `initial_z` | `0.0` / `0.0` / `-0.5` | Initial position in the original Z-up coordinates |
| `window_res_x` / `window_res_y` | `1280` / `900` | Window resolution |
| `rendering_quality` | `low` | Rendering quality |
| `start_controller` | `true` | `false` only displays the state of an already-running original ROS 2 project; no second controller is started |
| `odom_topic` | `/control/asr_sdm/odom` | Input odometry topic; remappable |
| `joint_topic` | `/control/joint_states` | Input joint-state topic; remappable |
| `teleop` | `false` | `true` starts the gamepad mapping, see below |

In graphical mode the initial view is above the water surface. Press `Z` to move the view down, scroll to zoom, and W/A/S/D to pan. In the left VIEW panel, the Trackball center can be set to follow one animated entity so you can watch the robot move forward.

#### Common combinations

```bash
# Default: graphical mode
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py

# No window
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py headless:=true

# Only display the state of the already-running original controller
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py start_controller:=false

# Add gamepad
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py teleop:=true
```

### Control and observation

In a second terminal, source the same environment and set the same `ROS_DOMAIN_ID`:

```bash
ros2 topic echo /asr_sdm/kinematic/status
ros2 topic echo /asr_sdm/kinematic/odometry --once
```

Keep only one of the following motion publishers running at a time:

```bash
# Forward
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.0, z: 0.0}}}'

# Turn (reverse: change z to -0.08)
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.0, z: 0.08}}}'

# Pitch (reverse: change y to -0.08)
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.08, z: 0.0}}}'

# Stop: after Ctrl+C stops publishing, the original controller's command timeout also halts the model
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand '{}'
```

Command semantics match the original controller, including linear velocity vector norm and curvature limits.

### Topics

| Topic | Description |
|---|---|
| `/control/asr_sdm/robot_cmd` | Input command driving the original kinematic controller |
| `/control/asr_sdm/odom` | Root kinematic pose in the original Z-up world |
| `/control/joint_states` | Original controller's six articulation joints and eight screw states |
| `/asr_sdm/kinematic/odometry` | Root kinematic state converted to NED; not physical ground truth |
| `/asr_sdm/kinematic/link_pose/<link>` | Pose of each of the 21 links fed to the AmphiX manual trajectory |
| `/asr_sdm/kinematic/pressure` | Hydrostatic pressure at the animated head depth, Pa; about 4905 Pa at the default 0.5 m |
| `/asr_sdm/kinematic/status` | `waiting_source` / `waiting_tf` / `active` / `stale_source` / `invalid_source`, etc. |

### Coordinates and synchronization

- World alignment is `C = Rx(pi)`: `(x, y, z) → (x, -y, -z)`, keeping the project's +X direction.
- Only `C` is left-multiplied onto the world pose; the local axes of URDF links and meshes are unchanged.
- The root→link TF from `robot_state_publisher` at the accepted JointState timestamp is used, matching odom within 30 ms; a full model state is published only when all 21 TFs are available.
- All animation input twists are zero, so only poses are replayed. The root output twist converts the original controller's world velocity into standard child/body form.
- On stale, frozen-timestamp or invalid input, the last complete model pose is held and the status is marked `stale` or `invalid`. On recovery, the latest complete original state is synchronized.
- No IMU is output: the ManualTrajectory interface cannot carry a correct linear acceleration. Cameras and sonars will be attached only when actually needed.

### Gamepad (optional)

Gamepad mapping is provided by the upstream `asr_sdm_teleop` package (`asr_sdm_teleop_node`) from the external `asr_sdm_robo` workspace: `/joy` → `/control/asr_sdm/robot_cmd`, consumed by the original control manager. Parameters live in `asr_sdm_teleop/config/asr_sdm_teleop.yaml`.

- Linear speed: L2/R2 triggers (larger one wins), `linear_scale: 0.12`
- Pitch: right stick vertical axis (`pitch_axis: 4`), `invert_pitch: true`
- Yaw: left stick horizontal axis (`angular_axis: 0`)
- A gamepad must be connected; `joy_node` defaults to `device_id: 0`

### Responsibilities

| Package / launch | Responsibility |
|---|---|
| `asr_sdm_amphix_kinematic` | Kinematic launch, pose bridge, AmphiX animation assembly; ships its own `data/physical_proxy.obj` tetrahedron used as the parser-required physical mesh |
| `asr_sdm_teleop` (external) | Gamepad mapping, reused directly (optional; only loaded with `teleop:=true`) |
| `asr_sdm` (external) | URDF, Xacro, and the decimated `meshes/visual` display meshes |
| `asr_sdm_control_manager` (external) | Kinematic controller, reused directly |

---



## 中文

复用原 ROS 2 项目的运动学控制管理器（`asr_sdm_control_manager`），由 `robot_state_publisher` 按原 URDF 计算连杆变换，桥接节点让 AmphiX 的 21 个手动轨迹动画实体跟随。本模式只是运动学，运动由原控制器的运动学状态给出，推力、质量、浮力和水阻均不参与求解。

所有消费机器人描述的环节都是编译型 C++：`scene_generator` 把展开后的 URDF 生成为 AmphiX 的 `.scn` 场景，`kinematic_bridge` 以 50 Hz 重发 `world_ned` 下的各连杆位姿。`xacro` 没有 C++ 实现，因此展开这一步仍由 Python launch 负责，再把结果交给两个可执行文件。

### 编译

本模式需要 ROS 2 Jazzy 的 `robot_state_publisher`、`xacro` 和 `joy`，以及两项前置：

1. AmphiX 自身的系统依赖。在 amphix 仓库根目录执行一次 `./setup-dev-env.sh`；`colcon build` 会连带编译 `amphix_core`，缺少这些依赖会在此阶段失败。
2. 外部工作区 `asr_sdm_robo`，本仓库不含其内容：

   ```bash
   git clone https://github.com/AmpRobo/asr_sdm_robo.git ~/asr_sdm_robo
   cd ~/asr_sdm_robo
   ./setup-dev-env.sh --common --ros      # --nvidia 只有感知/MPC 包需要
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install --parallel-workers 2 \
     --packages-up-to asr_sdm asr_sdm_control_manager asr_sdm_teleop
   ```

   运动学只用到 `asr_sdm`（URDF/Xacro 与网格）、`asr_sdm_control_manager` 和 `asr_sdm_control_msgs`，因此该部分构建对本模式已足够。`asr_sdm_teleop` 仅在手柄控制（`teleop:=true`）时需要。
   注意 `asr_sdm` 的安装空间必须包含 `meshes/visual`（由 `scripts/generate_visual_meshes.py` 生成的减面网格）；若该目录缺失，运动学会自动退回完整分辨率网格，加载时间和显存占用显著上升。旧的安装空间可能不含 `meshes/visual`，此时需重新 `colcon build --packages-select asr_sdm`。

下面的命令在本目录 `asr_sdm_ws`（colcon 工作区根目录）执行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/asr_sdm_robo/install/setup.bash
cd ~/amphix/asr_sdm_ws
colcon build --packages-up-to asr_sdm_amphix_kinematic
source install/setup.bash
```

启动前运行 `ros2 pkg prefix asr_sdm`，确认指向预期的模型安装，避免加载旧副本。

### 启动

所有终端 source 下列环境，并使用同一个未占用的 ROS domain（80 为示例）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/asr_sdm_robo/install/setup.bash
source ~/amphix/asr_sdm_ws/install/setup.bash
export ROS_DOMAIN_ID=80

ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py
```

默认启动原控制管理器、独立 `robot_state_publisher`、位姿桥接和 AmphiX，默认 `publish_control_cmd=false`，不发送硬件命令。默认图形模式为 1280×900、低渲染质量，初始原世界位置 `(0, 0, -0.5)`，即 AmphiX 中水下 0.5 m。没有可用 GPU 时加 `headless:=true`，改用 `amphix_simulator_nogpu`，位姿与压力链路不变，但没有窗口和视觉传感器。

#### 启动参数

| 参数 | 默认 | 作用 |
|---|---|---|
| `headless` | `false` | `true` 时不打开窗口，仍运行完整位姿与压力链路 |
| `initial_x` / `initial_y` / `initial_z` | `0.0` / `0.0` / `-0.5` | 原项目 Z-up 坐标下的初始位置 |
| `window_res_x` / `window_res_y` | `1280` / `900` | 窗口分辨率 |
| `rendering_quality` | `low` | 渲染质量 |
| `start_controller` | `true` | `false` 时只显示已运行的原 ROS 2 项目状态，不再启动第二个控制器 |
| `odom_topic` | `/control/asr_sdm/odom` | 输入里程计话题，可重映射 |
| `joint_topic` | `/control/joint_states` | 输入关节状态话题，可重映射 |
| `teleop` | `false` | `true` 时启动手柄映射，见下文 |

图形模式的初始视点在水面上方。按 `Z` 下移视点，滚轮缩放，W/A/S/D 平移；左侧 VIEW 的 Trackball center 可选择一个动画实体跟随，便于观察机器人前进。

#### 常用组合

```bash
# 默认：图形模式
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py

# 无窗口
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py headless:=true

# 只显示已运行的原控制器状态
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py start_controller:=false

# 加手柄
ros2 launch asr_sdm_amphix_kinematic kinematic.launch.py teleop:=true
```

### 控制与观察

在第二个终端 source 相同环境并设置相同 `ROS_DOMAIN_ID`：

```bash
ros2 topic echo /asr_sdm/kinematic/status
ros2 topic echo /asr_sdm/kinematic/odometry --once
```

持续发送下列一个命令即可，不要同时运行多个运动命令发布器：

```bash
# 前进
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.0, z: 0.0}}}'

# 转弯（反向：z 改为 -0.08）
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.0, z: 0.08}}}'

# 俯仰（反向：y 改为 -0.08）
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand \
  '{vel: {linear: {x: 0.08}, angular: {y: 0.08, z: 0.0}}}'

# 停止：Ctrl+C 停止发送后，原控制器的命令超时也会让模型停下
ros2 topic pub -r 10 /control/asr_sdm/robot_cmd \
  asr_sdm_control_msgs/msg/RobotCommand '{}'
```

命令语义与原控制器一致，包括线速度向量取模、曲率限制等。

### 话题

| 话题 | 说明 |
|---|---|
| `/control/asr_sdm/robot_cmd` | 输入命令，驱动原运动学控制器 |
| `/control/asr_sdm/odom` | 原控制器 Z-up 世界下的根部运动学位姿 |
| `/control/joint_states` | 原控制器的六个连接关节与八个螺旋状态 |
| `/asr_sdm/kinematic/odometry` | 转换为 NED 的根部运动学状态，非物理真值 |
| `/asr_sdm/kinematic/link_pose/<link>` | 21 个连杆逐个输入 AmphiX 手动轨迹的位姿 |
| `/asr_sdm/kinematic/pressure` | 动画头部所在深度的静水压力，Pa，默认 0.5 m 时约 4905 Pa |
| `/asr_sdm/kinematic/status` | `waiting_source` / `waiting_tf` / `active` / `stale_source` / `invalid_source` 等 |

### 坐标与同步

- 世界对齐为 `C = Rx(pi)`：`(x, y, z) → (x, -y, -z)`，保持项目的 +X 方向。
- 世界位姿只左乘 `C`，URDF 连杆与网格的局部轴保持不变。
- 使用 `robot_state_publisher` 在接受的 JointState 时间戳上的 root→link TF，匹配时间差不超过 30 ms 的 odom；21 个 TF 全部齐备才发布一整套模型状态。
- 所有动画输入 twist 为零，只回放位姿；根部输出的 twist 则把原控制器世界速度转换为标准 child/body 表达。
- 输入过期、时间戳冻结或无效时，保持最后一套完整模型位姿，状态标记为 `stale` 或 `invalid`；恢复后同步最新的完整原状态。
- 不输出 IMU：ManualTrajectory 的现有接口无法传入正确的线加速度。相机与声呐在确有需要时再挂载。

### 手柄（可选）

手柄映射由外部 `asr_sdm_robo` 工作区的 `asr_sdm_teleop` 包提供（`asr_sdm_teleop_node`）：`/joy` → `/control/asr_sdm/robot_cmd`，由原控制管理器消费。参数在 `asr_sdm_teleop/config/asr_sdm_teleop.yaml`。

- 线速度：L2/R2 扳机（取较大者），`linear_scale: 0.12`
- 俯仰：右摇杆纵轴（`pitch_axis: 4`），`invert_pitch: true`
- 偏航：左摇杆横轴（`angular_axis: 0`）
- 需要连接手柄，`joy_node` 默认使用 `device_id: 0`

### 责任划分

| 包 / launch | 负责 |
|---|---|
| `asr_sdm_amphix_kinematic` | 运动学启动、位姿桥接、AmphiX 动画拼装；自带 `data/physical_proxy.obj` 四面体，作为解析器要求的物理网格 |
| `asr_sdm_teleop`（外部） | 手柄映射，直接复用（可选，仅 `teleop:=true` 时加载） |
| `asr_sdm`（外部） | URDF、Xacro 与减面显示网格 `meshes/visual` |
| `asr_sdm_control_manager`（外部） | 运动学控制器，直接复用 |
