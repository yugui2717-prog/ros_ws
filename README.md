##改自北极熊战队导航项目，用于个人学习

# ROS 2 工作区

## 从 GitHub 获取工作区

源码已包含各依赖仓库的工作区文件，无需初始化子模块。大点云使用 Git LFS 保存。
安装 Git LFS 后，在克隆前运行 `git lfs install`。如果已经克隆，在工作区根目录运行
`git lfs pull` 下载点云。首次使用前请在 ROS 2 Humble 环境中运行 `colcon build --symlink-install`
生成本机的 `build/`、`install/` 和 `log/`。

## MID360 实车建图与导航

实车统一使用 [pb2025_nav_bringup](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/rm_navigation_reality_launch.py)。
主机 `enp100s0` 为 `192.168.1.50/24`，雷达为 `192.168.1.109`。
同一时间只运行一个实车入口。切换 ROS 域无法隔离物理雷达和串口。

每个 Bash 终端先执行

```bash
source ~/ros_ws/nav_console.bash
```

这会切换到工作区、加载 Humble 和本地安装、设置域 86 和本机通信。不会启动硬件或发命令。

启动终端保持运行，在同一台机器的第二个终端检查话题。

```bash
source ~/ros_ws/nav_console.bash
nav_topics
nav_status
```

只加载 `install/setup.bash` 不会自动切到域 86。若只看到 `/rosout` 和 `/parameter_events`，
对照启动日志中的 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY`。若启动时用的是其他域，
直接复制启动日志打印的整行 `ROS_DOMAIN_ID=… ROS_LOCALHOST_ONLY=… ros2 topic list …` 命令查询。
切换观察终端的域不会改变已运行进程的域。`nav_topics` 绕过 ROS 2 后台缓存。

### 独立建图

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  mapping_only:=true serial_mode:=receive_only
```

- 此模式自动启用 `slam:=true`，只读云台角，关闭导航控制器和速度转换。与 `serial_mode:=control`、`use_joy:=true`、`slam:=false` 互斥。
- 若已有反馈节点发布 `/navigation_serial/status`，使用 `serial_mode:=external`。只有云台机械锁在零位时才用 `serial_mode:=fixed`。已有雷达驱动时加 `start_driver:=false`。无显示器时加 `use_rviz:=false`。
- 水平静止初始化，等日志出现 `scan/TF ready`，且 RViz 的 Map 显示白色空闲区、黑色障碍、灰色未知区。红点为 `/obstacle_scan`。可打开 Local Terrain、Extended Terrain 和 Registered Scan 对照三维数据。
- 等待节点要求连续三帧各至少 20 个有效距离和可用的 `odom → base_footprint`，120 秒未就绪会退出。无图时检查雷达、有效云台反馈、TF 和周边可见障碍。默认扫描匹配与回环关闭，位姿由 Point-LIO 提供。仅静止或原地转动时，栅格可能一直保留第一帧，需平稳移动补扫。
- 原自定义栅格的抬车暂停、固定边界和逐格清除规则已停用。建图中不要搬车，搬动或定位明显漂移后重新初始化。地形点云会更新，栅格中仍可能残留临时障碍。

### 保存二维图和定位点云

独立建图和在线建图导航都可使用。停车，等待地图更新，在另一终端执行

```bash
source ~/ros_ws/nav_console.bash
nav_save maps/lab_01
```

等保存成功再关闭 RViz 或启动终端。省略目录时自动生成 `maps/pb_日期_时间/`。
等价命令为 `ros2 run pb2025_nav_bringup save_map maps/lab_01`。已有目录不会被覆盖。
保存脚本检查唯一的 `slam_toolbox` 地图发布者，在临时目录写齐三件套后再发布目标目录。

| 文件 | 数据来源 |
| --- | --- |
| `map.yaml`、`map.pgm` | Nav2 的 `/map_saver/save_map` 保存 `/map`。三值阈值为 0.19 和 0.65，重载时灰度 205 保持未知 |
| `map.pcd` | `/point_lio/get_point_map` 按需读取当前 iVox，按实车 TF 将 `camera_init` 下的 XYZ 转为 `map`。每个 20 cm 体素最多采样 8 个点，不覆盖 Point-LIO 的 `PCD/scans.pcd` |

两种地图使用同一坐标系，依次取样，时间戳可能不同。PCD 包含地面和高处结构，范围可能超出二维图，供 `small_gicp` 配准。大地图导出会占用 Point-LIO 处理时间，请保持停车。重载时指定同一目录里的 YAML 和 PCD，见下文“已有同场景配套地图”。

### 地形与地图数据流

```text
MID360 → Point-LIO → /cloud_registered + /aft_mapped_to_init
  → loam_interface → /registered_scan + /lidar_odometry
  → sensor_scan_generation → /odometry + odom → base_footprint
/registered_scan + /odometry
  → terrain_analysis → /terrain_map → Nav2 局部 IntensityVoxelLayer
  → terrain_analysis_ext（合并近场 /terrain_map）→ /terrain_map_ext
      ├─ Nav2 全局 IntensityVoxelLayer
      └─ pointcloud_to_laserscan → /obstacle_scan → slam_toolbox → /map
```

[实车参数](src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml)中近场半径 4 m，
地形点的 intensity 表示相对地面的高度，单位 m。扫描转换和两层代价地图都使用 0.1～2.0 m 的强度窗口。
扫描在 `base_footprint` 下，范围 0.3～10 m，地图分辨率 0.05 m。
必须使用本工作区支持强度过滤的 `pointcloud_to_laserscan`。
`slam:=false` 时仍运行两路地形分析，改由 `map_server` 发布地图、`small_gicp` 提供 `map → odom`。

[TF 链](MID360_TF.md) · [本次静止验证及回放记录](log/pb_terrain/README.md) · [旧版交接记录](MID360_NAV_HANDOVER.md)

## 仿真工作区（双终端启动说明）

当前配置：RMUL 2027 场地 + 固定云台（`base_to_gimbal_joint` fixed）+ Point-LIO +
slam_toolbox 建图 / Nav2 导航，Gazebo GUI + RViz。

## 每个终端都先执行这一段

两个终端必须使用**同一个** `ROS_DOMAIN_ID`，并且都先执行：

```bash
unset VIRTUAL_ENV FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source /home/yugui/ros_ws/install/setup.bash

export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority QT_QPA_PLATFORM=xcb
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
export LD_LIBRARY_PATH=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/opt/MVS' | paste -sd:)
```

- `ROS_DOMAIN_ID` 可换成别的编号；两个终端必须一致。
- `LD_LIBRARY_PATH` 必须去掉 `/opt/MVS`，否则 Point-LIO 会报
  `libusb_set_option: undefined symbol` 并退出。

## 终端 1：只启动 Gazebo 仿真（带 GUI）

```bash
ros2 launch sentry_swurdf_description rmul2027_sentry.launch.py \
  gui:=true rviz:=false goal_follower:=false odom_tf_broadcast:=false
```

等 Gazebo 窗口里场地和车加载出来后，再在终端 2 启动建图或导航。

## 终端 2 A：启动建图（Point-LIO + slam_toolbox）

```bash
ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  start_simulation:=false odom_source:=lio slam:=true \
  use_composition:=false gui:=false rviz:=true
```

建图说明：

- 建图速度：线速度最大 `0.9 m/s`，角速度最大 `0.6 rad/s`，加速度 `1.0`，
  recovery 使用 `navigate_to_pose_safe.xml`（不自动 backup）。
- Point-LIO 重力参数已按当前 `front_mid360` 姿态修正为 `[0, 0, -9.81]`。
- `base_to_gimbal_joint` 已固定，避免云台摆动导致 Point-LIO 发散。
- SLAM 扫描来自自过滤后的 `/velodyne_points`，高度过滤 `0.08~6.0 m`：
  20 cm 高地会进入障碍层，1 cm 中央控制区顶面和地面不会进障碍层。
- 中央控制区四周有 2.9° 不可见碰撞斜坡，车可以正常通过 1 cm 台面边。
- 20 cm 高地的物理 footprint 由 `highland_keepout_publisher` 加入
  local/global costmap，防止 2D SLAM 把高地内部清成 free 后规划穿墙。
- 姿态保护：真值 `|roll|` 或 `|pitch| > 15°` 时 50 Hz 停车并取消导航目标；
  触发后锁存，可用下面的服务解除：
  ```bash
  ros2 service call /sim_attitude_guard/reset std_srvs/srv/Empty
  ```
- 建图时优先在已建图/可见区域分段点 goal，不要直接点穿过未知区域的大目标；
  撞翻、`Collision detected` 后重建的地图不要保存。
- 保存建图结果：
  ```bash
  ros2 service call /map_saver/save_map nav2_msgs/srv/SaveMap \
    "{map_topic: map, map_url: '/home/yugui/ros_ws/maps/my_map/map', \
      image_format: 'pgm', map_mode: 'trinary', \
      free_thresh: 0.19, occupied_thresh: 0.65}"
  ```

## 终端 2 B：启动导航（原场地地图 + 稳定真值里程计）

```bash
ros2 launch sentry_swurdf_description rmul2027_minipc_nav.launch.py \
  start_simulation:=false odom_source:=gazebo_truth slam:=false \
  use_composition:=false gui:=false rviz:=true
```

导航说明：

- 使用原来的官方场地地图 `foray_rmul_2027_field/maps/rmul_2027/rmul_2027.yaml`
  （`512×352 @ 0.025 m/cell`），不是 SLAM 新建的地图。
- `odom_source:=gazebo_truth` 直接用 Gazebo `/odom`，不启动 Point-LIO 和
  small_gicp，没有 `GICP did not converge` 警告，地图与真值完全对齐。
- 导航速度保持原来的 `1.5 m/s` 和原恢复树。
- 高地 keepout、中央 1 cm 可通行、姿态保护在导航模式下同样生效。
- 如果要使用之前保存的 SLAM 地图测试，可额外加：
  `map:=/home/yugui/ros_ws/maps/rmul2027_slam_20261217_112303/map_world.yaml`
  （该地图是 `slam:=true` 时保存的，导航坐标使用世界坐标版 `map_world.yaml`）。

## 真机 MID360 SDK / ROS2 驱动（本机已有，已修复可迁移安装）

不需要重新安装 Livox SDK2，工作区里已经带了与 `PB_ros_ws` 一致的 SDK 头文件和
x86_64/arm64 预编译库：

- `src/pb2025_sentry_nav/livox_ros_driver2/Livox-SDK2/include/`
- `src/pb2025_sentry_nav/livox_ros_driver2/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so`
- `src/pb2025_sentry_nav/livox_ros_driver2/Livox-SDK2/lib/arm64/liblivox_lidar_sdk_shared.so`
- 驱动源码：`src/pb2025_sentry_nav/livox_ros_driver2/`
- 已编译节点：`install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node`

`CMakeLists.txt` 已把 `liblivox_lidar_sdk_shared.so` 安装到
`install/livox_ros_driver2/lib/`，并把驱动库 RUNPATH 设为 `$ORIGIN`，不再依赖旧的
`/home/yugui/ros_ws` 构建路径。改动 SDK 或 CMake 后建议清理该包重新编译：

```bash
rm -rf build/livox_ros_driver2 install/livox_ros_driver2
colcon build --symlink-install --packages-select livox_ros_driver2
```

迁移到另一台 Ubuntu：复制整个 `livox_ros_driver2` 目录（必须连同里面的 `Livox-SDK2/`），
目标架构是 x86_64 用 `lib/amd64`，ARM 小主机用 `lib/arm64`；其他架构需要重新编译 SDK2。
目标机需要 `apr`、PCL、ROS2 Humble 依赖，然后 `colcon build --packages-select livox_ros_driver2`。

单独启动真机驱动（调试用，已按实车配置设为 20 Hz、`frame_id=front_mid360`）：

```bash
source /opt/ros/humble/setup.bash
source /home/hxf/ros_ws/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

- 配置：`src/pb2025_sentry_nav/livox_ros_driver2/config/MID360_config.json`
  已按 `PB_ros_ws` 实车配置写为雷达 `192.168.1.109`、主机 `192.168.1.50`；
  实车导航启动使用的 `config/reality/mid360_user_config.json` 也同步为 `192.168.1.109`。
  如果实际雷达 IP 不同，两处都要改。
- 本机已使用 `enp100s0` 连接真机。换电脑时先核对网口名称、链路和本机静态 IP。
  可用以下命令检查连接
  ```bash
  ip -br addr show dev enp100s0
  ping -c 3 192.168.1.109
  ```
- 驱动以 `xfer_format: 4` 发布 `/livox/lidar`（`CustomMsg`）、
  `/livox/lidar/pointcloud`（`PointCloud2`）和 `/livox/imu`，Point-LIO 的
  `lid_topic: livox/lidar` / `imu_topic: livox/imu` 直接对应。

## 实车导航测试与串口下发

独立建图正在运行时，先停车保存并关闭。以下两种模式任选其一，每个终端先执行文首的环境命令。

### 没有先验地图，边走边建

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=true serial_mode:=receive_only
```

此命令启用 Nav2，默认示例只读串口。检查两层代价地图已经匹配当前地图和车身位置。
首张栅格到达前 Nav2 可能已激活，短暂出现 `no map received` 或 `out of bounds`。
SLAM 模式关闭 small_gicp，面板中 Localization 可以显示 inactive。按文首方法保存三件套。

**切换为 `serial_mode:=control` 前，先按下文“下发与停车”检查现场并停止所有旧指令源。**
控制模式不需要软件解锁。当前配置在反馈和里程计有效时即请求云台以 0.50 rad/s 旋转，无需导航目标。只启动一个双向串口节点。用 Nav2 Goal 选择已观测的空闲区。Nav2 负责平移，终点容差 15 cm。
关闭 RViz 会结束整套导航，请先保存。

### 已有同场景配套地图

把 `D` 指向同一次保存的地图目录。下面以自行指定的 lab_01 为例。

```bash
D="$HOME/ros_ws/maps/lab_01"
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=false serial_mode:=receive_only use_rviz:=true \
  map:="$D/map.yaml" prior_pcd_file:="$D/map.pcd"
```

`slam:=false` 不指定文件时加载 RMUL 2027 场地地图。实车参数
`small_gicp_relocalization.prior_in_map_frame` 已设为 true，适用于已在 map 坐标系
的 PCD。起点改变时先用 RViz 的 2D Pose Estimate 粗定位，验证车与墙体重合，
确认没有连续的 `GICP did not converge` 后再测试。
地图文件能成功加载不能证明实车已定位。

### 云台扫图与固定坐标速度

当前实车固件约定 `vx、vy` 沿 `odom` 固定轴，`wz` 只控制云台。下位机需要与上位机采用相同的初始方向、正方向和单位。
`odom` 为本次启动建立的局部参考系，不能直接当作地理坐标或重定位后的 `map`。
实车 [nav2_params.yaml](src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml) 中 `odom_velocity_with_gimbal: true` 使速度转换节点直接转发平滑后的平移分量。Nav2 使用与 odom 水平轴对齐的 `gimbal_yaw_fake`。云台角仍用于 TF。

- 原地扫图时，在 `slam:=true serial_mode:=control` 后加 `gimbal_only:=true`。串口将平移限幅设为零，即使收到非零平移请求也只写零平移。此时以 `nav_monitor` 的 TX 为准。该选项不约束下位机的其他控制源。
- 常规导航省略 `gimbal_only`。无平移请求时仅云台旋转，收到有效平移请求后允许底盘移动。平移输入中断 100 ms 后转为只发云台转速。串口反馈异常、里程计过期等检查仍有效。
- 云台转速初值为 `init_spin_speed`，当前 0.50 rad/s。收到 `/cmd_spin` 后保持最近设定值。停止发布、取消目标均不会清除这个转速。重启恢复配置初值。停止云台时，在同一 ROS 域执行下方命令并确认 TX 的 wz 为零。此命令不会取消平移目标。

```bash
ros2 topic pub --once /cmd_spin example_interfaces/msg/Float32 '{data: 0.0}'
```

### 下发与停车

**实车控制模式已取消上位机软件急停和手动解锁。** 主机只发送 IDLE 零速或 VELOCITY 速度命令。
切换前先取消旧目标，停止手柄、自旋及其他速度源，确认下位机能独立处理失联、停车和硬件急停。
速度和转速上限只能限制幅值，无法阻止旧目标持续产生新指令。

- 首次验证时架空车轮，核对云台方向、车头方向和定位。落地后在水平地面重新初始化。
- 正常停车请取消 RViz 导航目标，停止其他速度发布源，向 `/cmd_spin` 明确发送零值，核对实际轮速和云台。紧急情况使用独立硬件急停。
- **反馈恢复后，仍在运行的导航目标可能立即生成新速度并使底盘继续移动。** 串口节点会丢弃故障期间的请求，不会替你取消目标。
- 常规 `serial_mode:=control` 的串口节点限制合成线速度为 0.50 m/s，角速度为 0.50 rad/s。Nav2 的 FollowPath 线速度上限为 1.00 m/s，平滑器的 x、y 分量上限各为 0.30 m/s。串口节点 150 ms 未收到新 `/cmd_vel`、速度非有限、状态无效、反馈达到 200 ms、里程计采样或接收超过 350 ms、时间戳超前超过 50 ms 时，串口可用则发零速 IDLE。输入恢复后只接收新命令。云台设定值仍会持续生成新命令。断线期间由下位机处理失联停车。

本机使用 ROS 域 86 时，第二个终端执行 `source ~/ros_ws/nav_console.bash`。
用 `nav_status` 查看反馈和速度请求。仅在双向控制时用 `nav_monitor --once --hex` 对照请求、主机写入帧及下位机状态。
持续观察用 `nav_monitor`。监视器只订阅 ROS 话题，按 Ctrl+C 只会退出监视。建图时用 `nav_save` 保存地图。

| 监视结果 | 检查方向 |
| --- | --- |
| 请求为零或暂无 | 查看 RViz 目标状态、全局路径及局部代价地图，检查 Nav2 是否正在控制 |
| 请求非零，TX 为 IDLE | 检查请求时间、反馈序号、状态位、错误码、里程计延迟和主机校时。RX 状态位 0x04 表示下位机报告急停，需在下位机侧检查 |
| RX 为 59 | 比 57 多了下位机命令超时位 0x02。只读模式不发帧，出现 59 符合预期。控制时若持续为 59，核对下位机是否收到合法 IDLE 并刷新超时 |
| TX 为 VELOCITY，RX 为 57 但持续零速 | 对照同一时段的里程计，检查下位机 `Navigation_RxCommand`、`Navigation_CommandStatus`、`MiniPC_RxPacket.Target_V` 和电机输出 |

TX 表示主机串口已写完一帧，监视器会检查帧头、长度和 CRC。RX 是最近一次下位机反馈。
协议没有逐条速度命令的执行回执，单凭 TX 和在线状态无法判断电机是否执行。
控制模式的串口节点在首次成功写入、模式切换和持续发送速度期间记录 `TX #`。
非零请求被拦截时，查看 `Rejected cmd_vel` 后的原因和最近反馈。启动时第一帧 IDLE 正常。

速度通路为 Nav2 控制器 → `/cmd_vel_controller` → 平滑器 → `/cmd_vel_nav2_result` → `fake_vel_transform` → `/cmd_vel`
→ `navigation_serial_node` → STM32。实车平移速度沿 odom 轴，单位 m/s，云台角速度单位 rad/s。
USB CDC 使用 115200、8N1，50 Hz 发送 A5 5A 命令。默认自动寻找 VID/PID 为 0483:5740 的设备，
可显式指定 `port:=/dev/ttyACM0`。

如果出现 `Collision detected` 或 `Either of the start or goal pose are an obstacle`，
先取消目标，分别查看 Global Planner 和 Controller 的代价地图。终点白色不代表
车身与整段路径都能通过。检查起点、终点和路径是否压到障碍或膨胀区，移动障碍离开后
从不同角度补扫地面。搬车、跨场地或定位明显漂移后先保存，再在新场地水平静止重启。
单点和多点导航默认清图重试，不自动倒车脱困。规划器不走未知栅格。

其余 `serial_mode` 可选 `receive_only`（只读串口）、`external`（默认，订阅已有
`/navigation_serial/status`）、`fixed`（只适用于云台锁在零位）。导航栈本身会发布
`/cmd_vel`，请勿在只读验证时另启控制桥。已有雷达驱动时加 `start_driver:=false`。

### 实车 TF 与外参

- `src/sentry_swurdf_description/urdf/sentry_real.urdf` 中大云台零位与底盘平行。
  `front_mid360_joint` 相对云台的横滚、俯仰按静止 IMU 实测设为 −1.236° 和 −32.636°，
  偏航按 CAD 安装方向估计为 +90°，仍需用实车直行标定。IMU 无法单独测出安装偏航。
  `gimbal_joint_state.py` 使用状态位 0x10 有效的 `gimbal_yaw` 相对角（弧度），
  不再减去 `chassis_yaw`。相对角默认逆时针为正，`yaw_sign:=-1.0` 可反向，
  `yaw_offset` 可修正零位。反馈丢失后底盘 TF 停止更新，新的扫描无法可靠进入 SLAM。
- `pb2025_nav_bringup/config/reality/nav2_params.yaml` 中 Point-LIO 的重力为
  `[0, 0, -9.81]`。`mapping.extrinsic_T` 为 `[-0.011, -0.02329, 0.04412]`，
  旋转为单位阵，和 URDF 的 `front_mid360 → mid360_imu` 互逆。保持驱动外参为零。
  `loam_interface` 只给配准点云加 IMU 离地高度；更换安装位置时同步更新
  `loam_interface.imu_height` 和 URDF。
- 实车侧 `loam_interface` 通过静态 IMU 到雷达的外参计算雷达位姿，
  `sensor_scan_generation` 按扫描时间取云台 TF，避免把云台转动误认为车身转动。
  `/odometry` 的子坐标系是 `gimbal_yaw`。底盘姿态看
  `ros2 run tf2_ros tf2_echo map base_footprint`。
- 实车输入为 `/livox/lidar`（CustomMsg）和 `/livox/imu`，查看原始点云可订阅
  `/livox/lidar/pointcloud`。启动脚本自动排除 `/opt/MVS` 的库路径。

## 已保存的地图与建图程序快照

- 建图程序配置快照：`snapshots/sentry_mapping_program_20261217_112425.tar.gz`
- SLAM 建图存档：`maps/rmul2027_slam_20261217_112303/`
  - `map.pgm` / `map.yaml`：SLAM 坐标
  - `map_world.yaml`：导航用世界坐标（原点为 `map.yaml` 原点 + 出生点 `(1.25, 6.75)`）
  - `config/`：当次关键配置副本

## 修改 launch/配置后重编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --executor sequential --packages-select \
  navigation_serial sentry_swurdf_description loam_interface sensor_scan_generation \
  point_lio terrain_analysis terrain_analysis_ext pointcloud_to_laserscan pb_nav2_plugins \
  small_gicp_relocalization pb2025_nav_bringup \
  --cmake-args -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP="$HOME/small_gicp"
source install/setup.bash
```

## 停止

两个终端分别 `Ctrl+C`。如果 Gazebo/RViz 在退出时打印段错误，属于关闭阶段的已知现象；
确认没有残留进程可以用：

```bash
ps -eo pid,args | grep -E 'ign gazebo|rmul2027_minipc_nav|pointlio_mapping|controller_server'
```
