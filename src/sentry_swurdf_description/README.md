# sentry_swurdf_description

由 SolidWorks swURDF 插件实际导出的哨兵机器人，保留 **1,886 个可见组件、1,886 个 visual、1,886 个包围盒 collision**，共引用 414 个 STL。

> **传到新电脑后如何执行命令：请先看 [`新电脑运行说明.txt`](新电脑运行说明.txt)。**

## 编译和运行（推荐：可动演示）

本包面向 **ROS 2 Humble**。把整个 `sentry_swurdf_description` 目录放到工作空间的 `src/` 下，然后执行：

```bash
cd ~/urdf_ws  # 换成实际工作空间
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select sentry_swurdf_description --symlink-install
source install/setup.bash
ros2 launch sentry_swurdf_description move_demo.launch.py
```

该入口使用 `urdf/sentry_movable.urdf`，会打开 `joint_state_publisher_gui` 和 RViz。RViz 的 Fixed Frame 已设为 `world`；只看 TF 可 Add → TF，RobotModel 默认已开启。

迁移到另一台电脑时请复制**整个包目录**，不要只复制某个 launch 或 URDF。所有 STL 均通过 `package://sentry_swurdf_description/meshes/...` 引用，不依赖 `/home/yugui/urdf_ws`。

### 静态原始模型

```bash
source install/setup.bash
ros2 launch sentry_swurdf_description display.launch.py
```

`display.launch.py` 只显示原始 `urdf/sentry.urdf`，没有关节滑块；查看运动效果请使用 `move_demo.launch.py`。

## Gazebo Fortress / miniPC 场地

Gazebo 入口面向 **ROS 2 Humble + Gazebo Fortress（Ignition Gazebo 6）**。需要
`ros_gz_sim`、`ros_gz_bridge`；要使用 RMUL/RMUC 场地，还需要同一工作空间中已有
`rmu_gazebo_simulator` 及其资源包。

本机已经把完整包放到：

```text
/home/yugui/miniPC/sim_ws/src/sentry_swurdf_description
```

在这台 miniPC 上直接运行：

```bash
source /opt/ros/humble/setup.bash
source /home/yugui/miniPC/sim_ws/install/setup.bash
ros2 launch sentry_swurdf_description rmul_2025_sentry.launch.py
```

重新编译：

```bash
cd /home/yugui/miniPC/sim_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select sentry_swurdf_description --symlink-install
source install/setup.bash
```

默认加载 `rmul_2025` 场地，出生点为 `x=-4.3, y=3.5, z=0.277, yaw=0`。
该位置是平地；原先的 `x=-4.8, y=3.5` 会压到约 2 mm 高的 supply 区域边缘，
导致车体轻微倾斜、部分轮子看起来悬空。
`0.277 m` 是 RMU 2025 场地地面高度 `z≈0.2 m` 加上轮底到根节点的约
`0.077 m`；如果使用 `z=0` 的平地，应设为 `z=0.077`（空场地入口已自动使用
该值）。GUI 初始相机会自动移动到出生点上方；如需沿用
`rmu_gazebo_simulator` 的原相机，
可加 `camera_follow_spawn:=false`。可以切换 `rmu_gazebo_simulator` 已安装的
其他场地或修改出生点：

```bash
ros2 launch sentry_swurdf_description rmul_2025_sentry.launch.py \
  world:=rmuc_2025 x:=-4.8 y:=3.5 z:=0.277 yaw:=0.0
```

### RMUL 2027 场地

2027 场地作为独立的 `foray_rmul_2027_field` 资源包放在同一工作区，不再依赖
`rmu_gazebo_simulator` 的 2025 世界。该版本使用**西南内场角为 `(0,0)`** 的坐标：
内场 `12 × 8 m`，地面约 `z=0`。默认出生点为
`x=1.25, y=6.75, z=0.080, yaw=0`，位于约 3 mm 高的补给区；普通平地出生时用
`z=0.077`。地图和 PCD 位于
`foray_rmul_2027_field/maps/rmul_2027/`，其中栅格地图分辨率为 `0.025 m`、
origin 为 `[-0.4, -0.4, 0]`。

#### 接入 miniPC pb2025 Nav2 / Point-LIO（推荐）

`minipc_navigation.launch.py` 直接加载 miniPC 当前使用的 pb2025 Nav2 YAML，
只叠加 `config/minipc_sentry_simulation_overrides.yaml` 中的 Gazebo 差异。
话题、坐标系、Nav2 行为树和代价地图仍以 miniPC 工程为准；临时的
`goal_pose_follower.py` 不参与这条导航链。

**source 顺序很重要**：先 ROS 2，再 miniPC 导航工作区，最后仿真工作区。
本机当前验证环境为：

```bash
source /opt/ros/humble/setup.bash
source /home/yugui/miniPC/my_first_nav/install/setup.bash
source /home/yugui/urdf_ws/install/setup.bash
```

在实际 miniPC 上，把第二行换成其 pb2025 导航工作区的 `install/setup.bash`，
最后一行换成实际仿真工作区（例如 `/home/yugui/miniPC/sim_ws/install/setup.bash`）。
不要把旧的 `miniPC/sim_ws` 放在最后 source，以免加载其中的同名旧包。

### 当前验证启动命令（固定云台，Gazebo GUI + RViz，建图模式）

以下为当前本机验证过的完整启动命令（`ROS_DOMAIN_ID` 可按需更换，单独编号避免与旧进程冲突）：

```bash
unset VIRTUAL_ENV FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source /home/hxf/ros_ws/install/setup.bash

export ROS_DOMAIN_ID=69 ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority QT_QPA_PLATFORM=xcb
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export LD_LIBRARY_PATH=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/opt/MVS' | paste -sd:)

ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  odom_source:=lio slam:=true use_composition:=false \
  start_simulation:=true gui:=true rviz:=true
```

说明：
- 该模式使用 Point-LIO + slam_toolbox 在线建图，`base_to_gimbal_joint` 已固定为
  `fixed`，Gazebo 和 RViz 窗口都会打开。
- 建图时不要一开始就点穿过未知区域的大目标；优先在已建图/可见的通道里分段点
  goal，避开场地边角和未建图障碍物，避免高速撞击导致底盘侧翻或把 Point-LIO
  带飞。
- 如果改用已有地图定位模式，把 `slam:=true` 改为 `slam:=false`。

一条命令启动 Gazebo + miniPC 导航：

```bash
# SLAM 建图模式
ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  slam:=true gui:=false rviz:=false

# 已有 map/PCD 的先验定位模式
ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  slam:=false gui:=false rviz:=false
```

`gui:=false rviz:=false` 表示完全不打开窗口；需要看画面时用 `gui:=true
rviz:=true`。**同一条集成 launch 只能运行一次**，不要在另一个终端再启动一套
Gazebo/Nav2。重复启动会产生两套 `/clock`、同名节点和 TF 发布者，表现为
`TF_OLD_DATA`、Point-LIO `imu/lidar loop back`、定位跳变或节点反复清缓冲。

如果 Gazebo 已经单独运行，只追加导航栈：

```bash
ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  start_simulation:=false slam:=false use_composition:=false rviz:=false
```

也可以分两个终端：第一个终端启动 `rmul2027_sentry.launch.py` 时必须加
`goal_follower:=false odom_tf_broadcast:=false`，第二个终端启动
`minipc_navigation.launch.py slam:=false use_composition:=false rviz:=false`。
集成入口已经自动设置这两个选项，避免轻量跟随器或 Gazebo 与 Point-LIO 抢发
速度命令和 `odom -> base_footprint`。

miniPC 要求的 TF 职责保持为：

```text
map -> odom                  # slam_toolbox（SLAM）或 small_gicp（定位）
odom -> base_footprint       # sensor_scan_generation
base_footprint -> ... -> sentry_gimbal_link -> sentry_sensors_link -> front_mid360
sentry_gimbal_link -> gimbal_yaw
gimbal_yaw -> gimbal_yaw_fake  # fake_vel_transform
```

`front_mid360` 的父链经过 `base_to_gimbal_joint`。在导航/SLAM 仿真中，该关节已在
`urdf/sentry_gazebo.sdf`（及生成脚本 `tools/export_gazebo_urdf.py`）中设为 `fixed`，
MID360 和 IMU 与底盘刚性固定，避免底盘转弯时云台摆动被 Point-LIO 误认为车体运动。
如果要在其他仿真中演示云台 yaw 转动，需要恢复该关节的可动定义及位置控制器。
Gazebo 的 `/odom` 仅用于真值检查，不向导航 TF 树发布 `odom -> base_footprint`。

定位模式的 `init_pose: [1.25, 6.75, 0, 0, 0, 0]` 是初始 `map -> odom`，只对应
默认出生点和启动时 `odom -> base_footprint` 接近单位变换的情况。若从其他位置
启动，应在 RViz 使用 **2D Pose Estimate**，或向 `/initialpose` 发布当前
`map -> base_footprint` 位姿。仿真覆盖项已把 small_gicp 的初值参考 frame 设为
`base_footprint`，所以标准初值的 z 可以用 `0`，不需要手工补偿约 0.32 m 的
云台高度。仿真经 Point-LIO 下采样后的 `/registered_scan` 每帧只有约 200 个特征点，
因此 small_gicp 可能间歇提示 `GICP did not converge`；应结合 map 位姿是否稳定
判断，而不是只看这行警告。本次静止检查中，变换后的扫描点到 PCD 最近邻距离
中位数约 0.04 m。若持续不收敛并伴随 map 位姿明显漂移或跳变，先给准确初值，
并检查点云和 PCD 是否来自同一场地。

可用 Nav2 action 发送目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.85, y: 6.75, z: 0.0}, orientation: {w: 1.0}}}}"
```

2026-12-09 已在本机验证：SLAM 与先验定位均能输出 Point-LIO/loam/地形链和
TF；定位模式短距离 Nav2 目标返回 `SUCCEEDED`，到达后 map 位姿与 Gazebo 真值
相差约数厘米。该结果只代表这台 Ubuntu 上的仿真对接，不代表已经部署到实体
miniPC。

#### 普通 RViz / 轻量目标跟随

不启动 miniPC 导航时，2027 专用 RViz 可以随仿真一起启动：

```bash
ros2 launch sentry_swurdf_description rmul2027_sentry.launch.py rviz:=true
```

如果 Gazebo 已经在运行，则只追加 RViz：

```bash
source install/setup.bash
ros2 launch sentry_swurdf_description rviz_gazebo.launch.py
```

该配置使用 `odom` 作为 Fixed Frame，显示当前 SW 哨兵、TF 和 `/livox/lidar`，
直接复用 Gazebo 的 `/joint_states`，不会启动第二套关节发布器，也不会加载
2024/2025 地图。未启动 SLAM/Nav2 时不会自动发布 `/map`。默认会启动轻量
`goal_pose_follower.py`；运行 miniPC Nav2 时必须使用 `goal_follower:=false`
（集成 launch 已自动处理），但 RViz 的 **2D Goal Pose** 仍发布到 `/goal_pose`，
`bt_navigator` 会订阅该话题。

#### 用 2D Goal Pose 控制底盘

1. 在 RViz 顶部工具栏选择 **2D Goal Pose**；如果界面没有该工具，可通过工具栏
   的“+ / Add”添加 `SetGoal`，话题设为 `/goal_pose`。
2. 在 Gazebo 中可见的**空旷地面**点击目标位置，拖动箭头设置到点后的车头朝向。
3. 车辆先转向目标点，再前进；到达 XY 容差（默认 `0.12 m`）后原地转到最终朝向
   （容差 `0.12 rad`），随后制动停车。默认最大线速度 `0.30 m/s`、最大角速度
   `0.80 rad/s`。

查看状态或取消当前目标：

```bash
ros2 topic echo /sentry/goal_follower/status
ros2 topic pub --once /sentry/goal_follower/cancel std_msgs/msg/Bool "{data: true}"
```

这不是 Nav2：没有地图代价地图、全局路径规划或动态避障，不会绕开障碍。
如果目标位于平台/障碍内，或车辆被卡住约 3 个仿真秒，节点会停止并报告
`aborted`，此时应重新选择空旷目标。自动运动期间也不要同时用键盘发布
`/cmd_vel`，否则两个速度源会互相覆盖；需要键盘接管时先取消目标。

只启动 RViz、不启动目标跟随器：

```bash
ros2 launch sentry_swurdf_description rviz_gazebo.launch.py goal_follower:=false
```

以后接入 Nav2 时必须设置 `goal_follower:=false`，避免它与 Nav2 同时向
`/cmd_vel` 发命令。

若 Gazebo 的 **3D View / 3D Scene 空白**，或 `/livox/lidar` 中点几乎全是
`inf`，无需更换 URDF 或地图。本机 VMware SVGA/OpenGL 环境已验证：GUI 和
**传感器渲染都应使用 Ogre1**；世界文件中 Sensors 插件的
`<render_engine>ogre</render_engine>` 不能随意改回 Ogre2，否则 GPU lidar 可能
返回全 `inf`，导致 Point-LIO 没有有效输出。2027 入口默认使用 Ogre1
（`render_engine:=ogre`）和随包的 `config/rmul2027_gui.config`，并把相机移到
出生点上方。显卡和驱动完整支持 Ogre2 时可显式切换 **GUI**：

```bash
ros2 launch sentry_swurdf_description rmul2027_sentry.launch.py render_engine:=ogre2
```

该参数只切换 GUI，不会把雷达传感器渲染引擎改成 Ogre2。

如需使用世界文件自带的固定总览相机，加 `camera_follow_spawn:=false`；也可通过
`gui_config_path:=/path/to/gui.config` 使用自己的界面布局。该 GUI 布局改编自
`rmu_gazebo_simulator` 的 `gui.config`，Apache-2.0 许可证副本位于
`config/LICENSE-rmu_gazebo_simulator.txt`。

无界面测试：

```bash
ros2 launch sentry_swurdf_description rmul_2025_sentry.launch.py gui:=false
```

不依赖 RMU 场地包的空场地：

```bash
ros2 launch sentry_swurdf_description empty_gazebo_sentry.launch.py
```

### Gazebo 控制、传感器和 TF

模型在 Gazebo 中的名称固定为 `sentry`。桥接后可使用：

- `/joint_states`：Gazebo 全部 15 个活动关节的位置和速度。
- `/cmd_vel`：底盘速度命令，类型 `geometry_msgs/msg/Twist`。
- `/livox/lidar`：`sensor_msgs/msg/PointCloud2`，32 线、每圈 800 个水平采样，
  配置为 10 Hz，`frame_id=front_mid360`。
- `/livox/imu`：`sensor_msgs/msg/Imu`，配置为 200 Hz。
- `/odom`：平面里程计，约 50 Hz，`header.frame_id=odom`、
  `child_frame_id=base_footprint`。
- `/sentry/joint/<joint_name>/cmd_pos`：11 个上装/电机轴的位置命令，类型
  `std_msgs/msg/Float64`。

TF 链为：

```text
odom -> base_footprint -> base_link -> sentry_base_link
       -> sentry_gimbal_link -> ...
       -> sentry_sensors_link -> front_mid360
```

其中 `base_footprint -> base_link` 是高度 `0.077 m` 的固定变换；
`base_link -> sentry_base_link` 为单位变换。`odom -> base_footprint` 保持
`z=0` 和仅 yaw，不会把轮高重复叠加。ROS 控制、桥接、RSP、俯仰解算和 TF
节点均使用 `use_sim_time:=true`。

例如：

```bash
# 前进 0.2 m/s；发送零速度停止
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0}, angular: {z: 0.0}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# 云台 yaw 到 0.2 rad
ros2 topic pub --once \
  /sentry/joint/base_to_gimbal_joint/cmd_pos \
  std_msgs/msg/Float64 "{data: 0.2}"

# feed 回转到 0.1 rad；该轴在 Gazebo 中仍是独立目标
ros2 topic pub --once \
  /sentry/joint/base_to_feed_joint/cmd_pos \
  std_msgs/msg/Float64 "{data: 0.1}"

# 俯仰摇臂到 0.2 rad；其余三个四杆关节会一起解算
ros2 topic pub --once \
  /sentry/joint/sentry_gimbal_to_pitch_joint/cmd_pos \
  std_msgs/msg/Float64 "{data: 0.2}"
```

可命令的 `<joint_name>` 包括：`base_to_gimbal_joint`、`base_to_feed_joint`、
`sentry_gimbal_to_pitch_joint`、`sentry_gimbal_to_crank_joint`、
`sentry_crank_to_coupler_joint`、`sentry_motor_GM6020_1_frame_joint`、
`sentry_motor_GM6020_2_frame_joint`、`sentry_motor_M4310_1_frame_joint`、
`sentry_motor_M2006_1_frame_joint`、两个
`sentry_motor_M350800_{1,2}_frame_joint`。四个 M3508 底盘轮不使用位置控制器；
轮轴有阻尼，速度命令通过 `VelocityControl` 直接驱动底盘。

俯仰四杆由 `gazebo_pitch_controller.py` 统一协调。向
`sentry_gimbal_to_pitch_joint`、`sentry_motor_GM6020_2_frame_joint`、
`sentry_gimbal_to_crank_joint` 或 `sentry_crank_to_coupler_joint`
中任意一个原命令话题发送目标，都会先反解曲柄角，再同时发布四个协调目标；
不是把四个轴分别扔在原地。建议一次只由一个上游节点发命令，多个源同时发会以
最后一条命令为准。允许的 GM6020_2/曲柄角范围为 `-0.5～0.5 rad`，对应 pitch
约 `-0.485～0.441 rad`、coupler 约 `-0.552～0.322 rad`。

俯仰子装配（含两个随动 M350800 电机）在 Gazebo 中设为不受重力，且四个轴
使用低积分/零积分位置控制，避免小惯量连杆在 500 Hz 物理步长下产生极限环。
控制器保留了一个默认关闭的 `/joint_states` 外部误差修正参数
`position_feedback_gain`；实测开启过大会与内层 PID 形成低频摆动，一般不要
打开。若设置 `pitch_linkage_control:=false`，原四个高层话题不再解算；可直接向调试用
`/sentry/gz/pitch/{motor,crank,coupler,rocker}/cmd_pos` 发布各轴目标。
`base_to_gimbal_joint` 与 GM6020_1、`base_to_feed_joint` 与 M4310 的 mimic
关系尚未做同样的运动学联动。

检查传感器、里程计和 TF：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/lidar --once --field header
ros2 topic echo /odom --once --field child_frame_id
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link front_mid360
```

雷达实际速率会受 VMware/软件渲染影响；若 GUI 下达不到 10 Hz，可先用
`gui:=false` 对比，或继续降低导出脚本中的水平采样数。不要为了提高帧率直接
恢复数千个 collision。

如果只想向已经运行的 Gazebo `/world/default` 添加模型：

```bash
ros2 launch sentry_swurdf_description spawn_sentry.launch.py \
  x:=-4.3 y:=3.5 z:=0.277 yaw:=0 bridge_clock:=false
```

`bridge_clock:=false` 用于已有其他节点桥接 `/clock` 的情况。请避免重复生成同名
`sentry`，也不要同时启动会发布同名 `/cmd_vel`、`/joint_states` 的其他机器人
launch；当前接口按单哨兵模型设计。

### Gazebo 版本的边界

`urdf/sentry_gazebo.urdf` 和 `urdf/sentry_gazebo.sdf` 是由
`tools/export_gazebo_urdf.py` 从 `sentry_movable.urdf` 生成的仿真专用版本：

- 保留全部 1,886 个 visual 和本地 STL。
- 补入近似惯量，避免 Gazebo 删除零质量活动 link。
- 使用 1 个底盘盒和 4 个轮圆柱，共 5 个简化 collision。
- 四个底盘轮和两个上部轮为 continuous 关节；底盘轮带阻尼。
- 上装 11 个轴各有位置控制器，其中俯仰四轴由外部节点协调。
- 俯仰子装配的重力在 Gazebo 中被关闭，以换取稳定的位置级可视化；这不是
  经辨识的真实俯仰动力学。
- 有 Mid-360 近似点云/IMU 传感器和平面 odometry；没有相机等其他传感器。

**Gazebo 中尚未恢复全部 RViz mimic。** 俯仰四连杆已有协调解算；M4310 与
feed、GM6020_1 与 yaw 仍需分别发目标。`/cmd_vel` 使用
`VelocityControl` 运动学优先方案，不是真实麦轮动力学，也不会按真实传动比驱动
四个轮系。`/odom` 来自 Gazebo 模型位姿/速度，是仿真里程计，不是轮速计或
真实定位结果。

目前尚未接入 `rmoss_gz_base`、裁判系统和实体 miniPC 硬件驱动。miniPC 的
Point-LIO、loam_interface、sensor_scan_generation、small_gicp、地形分析与
Nav2 已能在本仿真中按原话题和原 frame 运行；这不等同于已经部署到实体 miniPC。
默认的 `goal_pose_follower.py` 只根据 Gazebo `/odom` 做点到点速度控制，不具备
定位、地图规划和避障能力，只适合轻量演示。完整导航应使用上面的 miniPC
Nav2 入口，并保持 `goal_follower:=false`；pb2025 原有的 `gimbal_yaw` /
`gimbal_yaw_fake` 接口已在 URDF/TF 中补齐，不需要为了仿真随意改导航 frame。

修改导出逻辑后可重新生成（需要 `numpy`、`scipy` 和 Gazebo `gz` 命令）：

```bash
python3 tools/export_gazebo_urdf.py
```

### 完整性校验

复制或解压后，可在源码包目录执行：

```bash
python3 tools/validate_package.py
```

它会检查三个 URDF 和 Gazebo SDF 的全部 mesh 是否存在、RViz 版本的
visual/collision 数量是否一致、关键 fixed/mimic 关节、Gazebo 简化 collision、
轮轴阻尼以及 SDF link/joint/plugin 数量是否正确。

- 根节点和 `base_to_sensors_joint` 保持 fixed。
- 云台 yaw 不单独显示 slider：`base_to_gimbal_joint` 通过 `mimic` 跟随 `sentry_motor_GM6020_1_frame_joint`，所以拖动 `GM6020_1` 会得到原来的 gimbal 转动效果。
- 底盘四个车轮分别由 `sentry_motor_M3508_1_frame_joint`、`_2_`、`_3_`、`_4_` 控制。每个 M3508 link 合并了 21 个电机零件和 231 个车轮零件，共 252 个 visual/collision；没有独立的 wheel slider 或 wheel TF。
- 云台俯仰由 `sentry_motor_GM6020_2_frame_joint` 输入，演示滑块范围为 `-0.5～0.5 rad`。GM6020_2 输出轴带动 `011_22` 曲柄，`011_16` 连杆再带动俯仰摇臂；不是把整个俯仰架直接按电机角度线性旋转。
- 俯仰主关节 `sentry_gimbal_to_pitch_joint` 位于真实轴承轴线：base 坐标 `y≈0.17909 m、z=0.50000 m`，而不是 GM6020_2 的空 TF 原点。曲柄关节为 `sentry_gimbal_to_crank_joint`，连杆关节为 `sentry_crank_to_coupler_joint`。这三个关节在 GUI 中隐藏，由 `scripts/pitch_linkage_publisher.py` 按四连杆几何实时解算；JSP 发出的 `/joint_states_raw` 经该节点覆盖后再发布到 `/joint_states`。
- 当前分组为：`sentry_pitch_link` 178 个 visual/collision，`sentry_pitch_crank_link` 12 个（电机转子、曲柄及 A 点紧固件），`sentry_pitch_coupler_link` 1 个（`011_16` 连杆）。GM6020_2 电机本体和 `YAW0` 保持在 yaw 侧。两个 M350800 关节挂在 pitch link 下，所以上轮和电机会随俯仰支架一起运动，但两个轮体仍各自由自己的滑块自转。几何与零件路径见 `reference/gm6020_2_pitch.json` 和 `reference/gm6020_2_linkage.json`。
- 上部两个轮体分别由 `sentry_motor_M350800_1_frame_joint` 和 `_2_` 控制。每个 M350800 link 只包含对应车轮的 `50A00_4` 外圈与 `0110_3` 轮毂两个 visual/collision，因此这两个滑块只转动各自的上部轮体，不会带动整个 gimbal 或其他结构。记录见 `reference/m350800_upper_wheels.json`。
- M2006 滑块 `sentry_motor_M2006_1_frame_joint` 只驱动供弹壳体内的拨弹转子：中央轮毂、输出联轴器以及 7 组径向轴、轴承和 POM 隔套共 53 个 visual/collision 随动。`0058_61` 外壳/底板、M2006 电机本体、固定导向件、供弹支架和弹丸留在 `sentry_feed_link`，不会跟着旋转。记录见 `reference/m2006_inner_rotor.json`。
- M4310 滑块现在通过 **1:1 开口带传动**驱动整个 feed 回转：`base_to_feed_joint` 以 `multiplier="1"` 跟随 `sentry_motor_M4310_1_frame_joint`，因此不再单独显示 `base_to_feed_joint` 滑块。M4310 输出转子、上方输出法兰及主动带轮组共 5 个 visual/collision 移到电机旋转 link；feed 侧从动带轮/法兰共 4 个移到 `sentry_feed_link`。两侧轴线均为 base `+Y`，开口带同向转动。记录见 `reference/m4310_feed_belt.json`。皮带本体保留在 base 中，不做带齿/带段变形动画；M4310 电机本体也保持固定。
- GM6020_1、GM6020_2、M2006、M4310、四个 M3508 和两个 M350800 均已有上述可见运动效果。

轮子中心位于对应电机轴线上；底盘轮拆分和合并记录见 `reference/wheel_split.json`。这里的“电机和轮子同组”以及俯仰分组都是可视化刚体分组，不区分定子、转子、麦轮内部滚轮；俯仰四连杆只按 CAD 尺寸还原位置级闭环关系，不做装配公差、受力或动力学仿真。关节轴向、限位和 effort/velocity 仅用于 RViz 可视化调试，**不是经过验证的真实机器人控制参数**；本包也不包含底盘、云台硬件驱动或 ros2_control 控制器。

## 坐标和原点

- 插件原始数值使用 SolidWorks 轴向，单位为米。
- 本包只在最外层增加 `world -> sentry_base_link` 固定旋转：`rpy="pi/2 0 -pi/2"`，对应 `URDF X=-SW Z, Y=-SW X, Z=SW Y`。
- Gazebo 导出时已经把该旋转烘焙到 `sentry_base_link`，因此仿真 URDF 中
  `base_link -> sentry_base_link` 必须保持单位变换，**不能再乘一次旧旋转**。
  `base_footprint` 位于地面，`base_link` 比它高 `0.077 m`。
- `front_mid360` 位于 `sentry_sensors_link` 的 CAD 初始安装点；当前朝向先与
  `base_link` 对齐，后续做点云/场地匹配时仍需校准实际雷达安装偏角。
- **没有移动或重算任何电机原点。** 10 个电机 frame 相对旧版 ROS URDF 的世界位置最大误差为 `1.11e-16 m`，旋转矩阵最大误差为 `1.41e-14`。
- 原始 SolidWorks 插件和 Windows 导出路径只作为来源记录保留在 `reference/` 中；本包编译、运行和重建都不会访问这些路径，迁移时不需要它们。

## 边界

- 原始 `urdf/sentry.urdf` 的全部关节都是 fixed，属于静态装配和坐标系模型；`urdf/sentry_movable.urdf` 保存了零件分组、关节和 mimic 关系，`move_demo.launch.py` 还会在运行时设置演示范围并启动俯仰四连杆节点。它仍不是可直接控制的底盘/云台动力学模型。
- collision 是插件生成的零件包围盒，不是精确凸包；惯量来自 SolidWorks 默认材料/密度，只能作几何参考，不能直接用于选型或控制仿真。
- 唯一未出现在本次组件映射中的 `0033_9.STEP-2` 已查明在 SW 中为隐藏状态（`Visible=0`），不是漏导出的可见零件。
- 导出日志有 57 个网格拓扑警告；自动修复后仍有 3 个未通过复验：`CTRBOARD_H7...`、`M30001_1_1...`、`NONE_1163232_1...`。它们不影响本次 visual 文件存在性校验，但若做接触/动力学仿真需另行处理。

## 核验

`reference/plugin_export_verification.json` 记录组件、网格、缺失文件和电机 FK 误差；`reference/motor_frames.*` 是旧版实测电机坐标清单。

## 可选：从原始 URDF 重建可动版本

`tools/` 收纳了轮子合并、M350800、GM6020_2 四连杆、M2006 内转子和 M4310/feed 1:1 带轮分组脚本，以及重建所需的 `tools/data/sentry_components.json`。正常运行 demo **不需要**执行这些脚本，也不需要 numpy/scipy；只有重新生成 `sentry_movable.urdf` 时才需要。

```bash
python3 tools/rebuild_movable.py --overwrite
```

该命令会先把当前生成的 URDF 和 JSON 报告备份到系统临时目录，再从 `urdf/sentry.urdf` 按固定顺序重建。详细顺序见 `tools/README.md`。
