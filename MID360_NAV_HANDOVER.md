# MID360 实车建图与导航交接记录

2026 年 12 月 17 日 · `/home/hxf/ros_ws` · ROS 2 Humble · 实车主机时间 UTC+8

> **更新于同日 22 时后**　以下第 1～7 节是旧版历史记录。当前实车已切换为 PB 的 `terrain_analysis`、`terrain_analysis_ext`、`pointcloud_to_laserscan` 和 `slam_toolbox`。原栅格包只作归档。启动、配套保存与 TF 以 [工作区说明](README.md)、[当前 TF 链](MID360_TF.md) 和 [验证记录](log/pb_terrain/README.md) 为准。底盘实际运动仍未验证。

> **串口更新**　历史记录中的上位机急停锁存、解锁服务、`nav_enable` 和 `nav_stop` 已移除。当前控制模式收到有效新指令即可下发，异常时发零速 IDLE。具体操作见[下发与停车](README.md#下发与停车)。

## 1. 交接结论

- **已跑通实时建图和地图保存。** 实车从空白地图起步，MID360 点云经 Point-LIO 生成二维栅格，Nav2 能读取地图、接受 RViz 目标并产生速度。保存时可同时导出同一坐标系的 YAML、PGM 和 PCD。
- **已确认有一轮非零速度到达电控。** 21:17 这一轮主机写出 3,025 帧非零速度，现场确认电控看到了非零目标。同期底盘反馈始终为零，里程计首末位置只相差 3.1 mm。**实车自主行驶到点尚未验证通过。**
- **关停时**，导航、串口监视和操作终端均已关闭，等待中的解锁调用也已结束。ROS 域 86 无节点，`/dev/ttyACM0` 已释放。最后一轮从当前位置重新建图，没有加载旧图，也没有保存这轮地图。
- **仍需处理**主机时间跳变、USB 断连、下位机从目标速度到车轮输出的执行过程、雷达安装偏航标定。小陀螺只完成了超时逻辑和编译，没有实车自旋验证。现有保护仍保留。

[实车 TF 链](MID360_TF.md) · [启动与操作说明](README.md) · [串口实测报告](log/serial_20261217_211715/README.md) · [逐帧数据](log/serial_20261217_211715/frames.csv) · [速度对照图](log/serial_20261217_211715/speeds.png)

## 2. 做过的改动

工作区接手时已经有 Livox 驱动、Point-LIO、Nav2、仿真工程和串口协议。下文按本次实车工作及现场记录整理。根目录没有统一的 Git 提交基线，早期适配另列在第 6 节，避免把此前已有的功能都计为本次新增。

### 2.1 从三维点云生成二维地图

新增 [mid360_mapping](backup/retired_mid360/mid360_mapping/) 包，包含三个启动入口、[栅格节点](backup/retired_mid360/mid360_mapping/src/grid_node.cpp)、[投影算法](backup/retired_mid360/mid360_mapping/src/projection.cpp)、[姿态过滤与点云保存](backup/retired_mid360/mid360_mapping/src/scan_filter.cpp)、保存脚本、两份 RViz 配置和测试。

| 入口 | 用途和默认行为 |
| --- | --- |
| [grid.launch.py](backup/retired_mid360/mid360_mapping/launch/grid.launch.py) | 只启动 `mid360_grid`，接收已有 Point-LIO 数据 |
| [mapping.launch.py](backup/retired_mid360/mid360_mapping/launch/mapping.launch.py) | 独立建图。`robot_mode:=lidar` 为默认，仅用雷达。`serial` 只读串口获取云台角，`topic` 复用已有反馈。后两种显示车身 |
| [navigation.launch.py](backup/retired_mid360/mid360_mapping/launch/navigation.launch.py) | 无先验地图，边建图边导航。默认 `serial_mode:=receive_only`，`control` 才启用双向串口。共用一套驱动、Point-LIO 和串口节点 |

**数据流**按 `/livox/lidar` 和 `/livox/imu` → Point-LIO → `/cloud_registered` 与 `/aft_mapped_to_init` → `mid360_grid` → `/map` 运行。驱动还提供 `/livox/lidar/pointcloud` 供 RViz 直接查看原始点云。

| 改动 | 当前实现 |
| --- | --- |
| 点云配对 | 两路输入在 `camera_init` 下按帧末时间戳严格配对，队列长度 10。检查坐标系、点云长度和 FLOAT32 XYZ，过滤异常值，避免重复变换已配准点云 |
| 栅格范围 | 默认 40 m × 40 m，每格 5 cm，共 800 × 800 格，原点 (−20, −20) m。每边最多 4,096 格，超界提示。有更新时按 2 Hz 发布 `OccupancyGrid`，QoS 为 Reliable 和 Transient Local |
| 障碍与空闲 | 离地高度按 `点云 z − 当前 IMU z + 0.31 m` 计算。平面距离 0.4～12 m，离地 0.08～1.00 m 记作障碍。按 720 个方向保留最近遮挡，只用近地射线清空，减少矮台阶漏检 |
| 抗噪与清除 | 每格每帧计一次，障碍优先。击中加 3，空闲减 1，得分限制在 −6～12。达到 4 记为占用，低至 −2 记为空闲，其余未知。重复观测可以清掉临时障碍 |
| 抬车与倾斜 | 相对初始姿态倾斜超过 12°，或 IMU 相对初始高度变化超过 8 cm，暂停写图。恢复后再等 5 帧。Point-LIO 仍运行，搬车后可能留下残影。当前适用于平整地面，未加入回环优化 |
| 文件保存 | [save_map](backup/retired_mid360/mid360_mapping/scripts/save_map) 调用 `/mid360_grid/save_map`，为每次快照新建目录，拒绝覆盖和多个 `/map` 发布者。缺少配套服务时仅保存二维图。关闭 Point-LIO 自动写盘，保护原 `scans.pcd` |
| 栅格重载 | PGM 使用三值模式，`free_thresh` 从 0.25 调为 0.19，`occupied_thresh` 为 0.65。这样灰度 205 的未知格在本机 Nav2 重载后仍为未知 |
| 配套点云 | 同一时刻导出 `map` 坐标系 XYZ 点云，XY 与栅格对齐，Z 分层 8 cm，至少两帧观测，最多 100 万个体素。移除栅格已清除的障碍，先写 `.pcd.partial` 再改名。若重复观测不足，可能只留下二维文件 |

### 2.2 车身倾斜、旋转云台与里程计

- 在 [实车描述包](src/sentry_swurdf_description/) 增加 [sentry_real.urdf](src/sentry_swurdf_description/urdf/sentry_real.urdf)、[实车启动](src/sentry_swurdf_description/launch/real_robot_description.launch.py)与[配置](src/sentry_swurdf_description/config/real_robot_description.yaml)、[gimbal_joint_state.py](src/sentry_swurdf_description/scripts/gimbal_joint_state.py)，并补齐安装和依赖。大云台为可转动关节。`robot_state_publisher` 发布频率上限设为 200 Hz，实际关节更新取决于串口反馈。
- 现场确认 `gimbal_yaw` 已是**云台相对底盘**的角度，单位 rad。脚本检查状态位 `0x10` 和数值有效性，以 `yaw_sign × gimbal_yaw + yaw_offset` 归一化后送到 `base_to_gimbal_joint`，默认方向 +1、偏置 0，无须再减 `chassis_yaw`。丢失有效反馈时暂停更新关节。
- 用静止 IMU 估计安装横滚 −1.236°、俯仰 −32.636°。安装偏航 +90° 来自 CAD，仍需直行标定。修正后一次静止测量中，底盘横滚约 −0.046°、俯仰约 +0.044°。雷达一度俯仰到约 −67°，现场确认当时有抬车或倾斜。
- 驱动外参保持零。URDF 中 `front_mid360 → mid360_imu` 平移为 (0.011, 0.02329, −0.04412) m。Point-LIO 使用逆向平移，旋转为单位阵。重力与初始重力设为 (0, 0, −9.81) m/s²。
- [loam_interface](src/pb2025_sentry_nav/loam_interface/src/loam_interface.cpp) 按 IMU 位姿和静态外参计算雷达位姿，对已配准点云只补 0.31 m 离地高度。[sensor_scan_generation](src/pb2025_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp) 按扫描时刻查询云台和底盘 TF，缺失时跳过该帧，避免把雷达倾角赋给车身。发布 `odom → base_footprint`，`/odometry` 的子坐标系为 `gimbal_yaw`，速度由相邻位姿差分得到，仅在 `0 < Δt < 0.5 s` 时计算。
- 独立建图开启 `camera_init → aft_mapped`。在线导航关闭这段 TF，使用 Point-LIO 的位姿消息。两种入口都由栅格节点发布 `map → camera_init`，默认 Z 为 +0.31 m。在线导航的完整关系见 [TF 链](MID360_TF.md)。

### 2.3 Point-LIO、Nav2 和已有地图定位

主要改动集中在 [实车参数](src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml) 和 [bringup 启动文件](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/)。

| 模块 | 改动与作用 |
| --- | --- |
| Point-LIO | `init_map_size` 从 10 调到 15000，`point_filter_num` 从 8 调到 4。表面点和地图的体素滤波尺寸分别调为 0.08、0.10 m，`plane_thr` 为 0.05，局部网格为 0.20 m。里程计改成与帧末点云对应 |
| 实时地图来源 | 在线导航设置 `slam_external_map:=true`，只让 `mid360_grid` 发布 `/map`，`map → odom` 为静态单位变换。原实车 [`slam:=true` 入口](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/slam_launch.py)保留 `/terrain_map_ext → /obstacle_scan → slam_toolbox`，等扫描和 TF 就绪再启用。仿真保留独立输入 |
| 已有地图 | 原实车[定位入口](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py)在 `slam:=false` 时支持指定同一场景、同一原点的 YAML 与 PCD。未指定时默认使用 RMUL 2027 场地图。[small_gicp](src/pb2025_sentry_nav/small_gicp_relocalization/src/small_gicp_relocalization.cpp) 增加 `prior_in_map_frame`，实车设为真，避免对已在 `map` 下的 PCD 再套安装外参 |
| 地形处理 | `terrain_analysis` 和 `terrain_analysis_ext` 的里程计输入重映射到 `/odometry`，循环复用单线程执行器。局部代价地图体素层的最低障碍高度改为 −1.0 m。调整地面和高度范围，`minDyObsRelZ=-0.9`、`maxRelZ=0.8`、`lowerBoundZ=-2.1`、`upperBoundZ=0.1`、`terrainUnderVehicle=-0.15` |
| 规划与避障 | 局部、全局代价地图分别使用 `/terrain_map`、`/terrain_map_ext`。机器人半径 0.20 m，膨胀半径从 0.70 调到 0.40 m。Theta* 禁止规划经过未知格。切换到已有的[单点安全行为树](src/pb2025_sentry_nav/pb2025_nav_bringup/behavior_trees/navigate_to_pose_safe.xml)，新增[多点行为树](src/pb2025_sentry_nav/pb2025_nav_bringup/behavior_trees/navigate_through_poses_safe.xml)，清图、等待和重试，取消自动倒车脱困 |
| 控制与平滑 | 默认平移，关闭自动朝向控制，XY 到点容差 0.15 m。横向速度判定阈值从 0.5 调到 0.001 m/s，接近目标 0.5 m 内减速，最低接近速度 0.06 m/s。平滑器按比例限速，平移加速上限 0.6 m/s²、减速幅值上限 1.5 m/s²，输入超时 0.15 s |
| 启动和显示 | 实车默认启用车身模型，关闭手柄和组合式启动。支持 `start_driver:=false` 复用已有驱动或回放。独立建图、在线导航各自配置 RViz，可检查俯视图、车身侧视图、配准点云和代价地图 |

### 2.4 速度转换、串口下发和监视

`Nav2 → /cmd_vel_nav2_result → fake_vel_transform → /cmd_vel → navigation_serial_node → STM32`

- [fake_vel_transform](src/pb2025_sentry_nav/fake_vel_transform/src/fake_vel_transform.cpp) 结合 `/odometry` 与 `/local_plan`，按当前云台偏航的负角旋转平移速度，转为电控要求的云台坐标系。补充有限值检查和 500 ms 输入时效检查，清除过期平移命令。Nav2 使用 `gimbal_yaw_fake`。
- [串口节点](src/navigation_serial/src/navigation_serial_node.cpp) 支持只读、独占文件锁、状态反馈和里程计检查。在线导航默认只读，原 [rm_navigation_reality_launch.py](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/rm_navigation_reality_launch.py) 默认 `external` 复用外部反馈。`fixed` 仅适合云台锁定零位。硬件由单个进程持有，切换 ROS 域无法隔离同一串口或雷达。
- 双向 `control` 模式启动和重连时锁停，速度上限为合成线速度 0.30 m/s、角速度 0.50 rad/s。150 ms 没有新请求时在已解锁状态下发送 IDLE。反馈超时 200 ms、状态无效、序号异常、里程计接收或采样滞后超过 350 ms、时间戳超前超过 50 ms 会触发锁停。
- 解锁服务 `/navigation_serial_node/set_estop` 检查反馈、里程计和当前速度。有效非零请求尚在时拒绝解锁。解锁先发 IDLE，等下位机清除急停位后清掉缓存命令。旧目标需在 Nav2 中取消，串口节点不会替用户取消 Goal。
- 新增 `/navigation_serial/tx_frame`，在完整写入命令帧后按需发布原始字节。新增只读 [serial_monitor](src/navigation_serial/scripts/serial_monitor)，同时看请求、实际写入、反馈及 CRC。更新包依赖、测试和 [串口说明](src/navigation_serial/README.md)。
- 根目录新增 [nav_console.bash](nav_console.bash)，提供 `nav_status`、`nav_monitor`、`nav_enable`、`nav_stop`、`nav_save`。加载脚本只配置环境和函数。运行 `nav_monitor --once --hex` 可读一组原始帧，不另开串口。
- **小陀螺只完成部分工作。** 默认自旋速度由 3.14 改为 0。已有 `/cmd_spin` 使用 `example_interfaces/msg/Float32`，单位 rad/s。增加非有限值过滤、互斥和单调时钟超时，实车 `spin_timeout_ms=250`，50 Hz 定时检查。该输入可单独产生角速度，也可叠加在导航角速度上。没有增加“仅有 Goal 才自旋”的条件。新代码已编译，旧进程未热更新，未新增 `nav_spin` 命令，未实测超时清零或车轮自旋。

## 3. 现场问题与处理结果

### 3.1 为什么点了 Goal，车仍可能不动

| 现象 | 已查到的情况与处理 |
| --- | --- |
| 车身在 RViz 中歪斜，云台转动时底盘方向不可信 | 重新区分 IMU、雷达、云台和底盘坐标系，按实测关节角和扫描时间计算底盘位姿。静止倾斜已改善，行驶朝向仍待标定 |
| `Collision detected`、`Controller patience exceeded`、`Either of the start or goal pose are an obstacle` | 目标 (−1.08, 0.63) m 失败时，实时最近障碍约 0.8 m，历史栅格在车旁约 0.2 m 仍有离地约 0.6 m 的障碍。现场确认搬过车。已另存旧图，从新位置重新建图。清代价地图后，底层栅格仍可能重新写入旧障碍 |
| 新图也有规划失败 | 后续对 (−1.25, −2.02) m、(−3.93, 2.53) m 等目标也出现无路径或起终点占用。需分别检查目标、车身范围和沿途的全局及局部代价，不能把每次失败都归因于搬车 |
| 有速度请求，电控 `Target_V` 为零 | 实际遇到过请求非零但 TX 为 ESTOP 的情况。IDLE、ESTOP、命令超时都会让业务目标为零。增加 TX 回显和只读监视后，可直接对齐请求、写入和反馈 |
| 已收到非零目标，车轮仍无有效行驶迹象 | 21:17 的完整对照见第 4 节。上位机未取得下位机固件源码和各轮控制量，无法确定选控、单位换算、输出或反馈哪一步存在问题 |
| `Failed to make progress`、`Goal failed` | 当前 Nav2 进度检查要求 10 s 内移动 0.5 m。多轮测试只有毫米级位姿变化，控制器中止并清图重试。连续点击还会更新或替换原目标，已按现场要求由现场人员点 Goal |
| 偶发低于期望频率 | 日志有控制循环未达 20 Hz、规划循环未达 10 Hz、行为树 tick 超时和未指定 goal checker 的提示。后者使用已加载的唯一插件。尚无证据表明这些提示单独导致底盘不动 |

### 3.2 时间、串口与显示问题

| 问题 | 处理结果及剩余影响 |
| --- | --- |
| 主机校时跳变 | 出现 `Moved backwards in time`、`imu loop back, clear deque`、`Invalid or stale odometry. ESTOP latched.`。时间跳变会让新到的里程计也超出允许范围。已核实多次触发，未改系统校时配置，仍可能复现 |
| USB CDC 掉线和重新枚举 | 出现 `Input/output error`、`device removed or hung up`、设备路径短暂消失。串口可自动重连，重连后锁停。换过 USB 接口，板端序号也曾从 22248 回到 1。插拔、复位、线材或供电各自的影响未分清 |
| 关节反馈中断 | `Missing valid navigation_serial/status` 后，关节和车身 TF 停止更新，出现过去或未来时间外推、代价地图丢帧。投影仍可独立处理有效点云。恢复串口后要再次核对 TF 和时间 |
| 解锁结果不明确 | 曾出现 `set_estop` 响应发送超时和等待中的服务调用。仅凭客户端返回无法确认下位机状态。关停时已结束遗留调用 |
| RViz 状态与退出异常 | 无图入口使用 Point-LIO，不启动 AMCL 或 small_gicp，`Localization inactive` 可与 `Navigation active` 同时出现。RViz 曾报 GLSL 链接错误，现场仍能看到地图。21:31 和 21:45 退出时报 `-11`，原因未解决，最后未残留进程 |

## 4. 串口证据和实车时间线

### 4.1 一次电控已看到非零目标的完整记录

2026-12-17 21:17:15.817 至 21:18:17.290，目标 (−1.44, 0.67) m。按 [CSV 原始字节](log/serial_20261217_211715/frames.csv) 重新解码了所有命令，核对长度、帧头、CRC、序号和速度。

| 观察位置 | 结果 |
| --- | --- |
| 主机写入 | 负载序号 22369～25445 连续，合计 3,077 帧，约 50 Hz。3,025 帧 VELOCITY、52 帧 IDLE、0 帧 ESTOP |
| 速度与标志 | 合成线速度峰值 0.300 m/s，角速度始终 0，flags 始终 0。21:17:33.039 的第 23232 号命令为 `vx = −0.140543 m/s`、`vy = −0.265043 m/s` |
| 电控与反馈 | 现场确认电控看到非零目标。采样到 3,077 个不同的状态序号，`status=57`、`error_code=0`，反馈 vx、vy、wz 全为 0 |
| 里程计与结果 | 首末平面位置相差 3.1 mm，最大偏离起点 6.3 mm。未观察到有效行驶，Nav2 因无进展结束目标 |

每行以主机 TX 为基准，附上最近收到的反馈和位姿。命令序号与状态序号独立递增，协议没有逐条命令的执行回执。**这次记录证明主机写出了有效的非零速度，现场也观察到电控目标变化。其他时段仍需按当时的帧判断。**

**电控对照口径**

帧字段可查[协议实现](src/navigation_serial/src/protocol.cpp)和[状态消息](src/navigation_serial/msg/ChassisStatus.msg)。本机协议说明位于 `~/sentry_nav_mapping/navigation_serial_protocol.md`。

- USB CDC 115200、8N1。命令为 `A5 5A 01 01` 开头的 30 字节小端帧，22 字节负载依次为 `stamp_ms、vx、vy、wz、mode、flags、seq`。CRC16-CCITT-FALSE 覆盖版本字节至负载末尾。状态帧共 38 字节，每秒另有一次 16 字节时间同步请求和响应。
- `mode` 的 0、1、2 分别对应空闲、速度和急停。`flags` 的 bit0 表示小陀螺，bit1 表示下位机闭环。现场说明当前固件直接使用 `MiniPC_RxPacket.Target_V`，无须额外标志位。
- 状态字 bit0～bit5 依次表示在线、命令超时、急停、IMU 有效、云台有效、速度反馈有效。现场常见值 57 表示在线且上述三项反馈有效，59 另有命令超时，61 另有急停。状态字不包含遥控器选控信息。

### 4.2 现场关键事件

本机 ROS 日志可按下列记录交叉核对。系统清理 `~/.ros/log` 后，链接可能失效。

[21:09 启动后的串口日志](../.ros/log/navigation_serial_node_6518_1797512981943.log) · [同轮 Nav2 目标日志](../.ros/log/bt_navigator_6548_1797512982013.log) · [最后一轮串口日志](../.ros/log/navigation_serial_node_11795_1797514408485.log) · [最后一轮关停日志](../.ros/log/2026-12-17-21-33-27-748004-RMsentry-11780/launch.log)

| 主机时间 | 记录与判断 |
| --- | --- |
| 19:13～20:43 | 从静止样图到实车建图，验证保存、回放和配套点云。换电池期间暂停，恢复后检查云台、车身和地面高度 |
| 20:44～20:48 | 启动实车在线导航。经现场授权做了一次低速短目标测试，从 (0.16, −0.03) m 到 (−0.04, 0.05) m，约 1.65 s 后取消。请求峰值约 0.116 m/s，反馈为零，位姿变化约 1.7 mm。当时尚无逐帧 TX 回显，无法追溯该次写入的具体速度 |
| 20:49～20:58 | 出现碰撞和起终点占用，抬车时栅格暂停再恢复。保留旧图后从新位置建图，现场接手点击目标 |
| 20:58～21:04 | 观察到 2 s 写入 3,032 字节，状态曾为 61。20:59:07 出现 USB 断连。随后解除急停到 57，仍未确认行驶。保存过新位置静态样图，之后加入发送帧监视 |
| 21:09～21:11 | 换电、重启后新建图。21:10:45 时钟回跳约 460 ms，里程计一度超前约 435 ms，串口锁停。21:10:55 起约一分钟内，3,023 个非零请求采样对应的 TX 全为零速 ESTOP |
| 21:13～21:22 | 21:13:57 串口写失败，约 7 s 后恢复。21:17 发生上表所示的非零下发。21:20:36 起另有 2,661 帧非零命令，反馈仍为零。21:21:29～21:21:33 USB 再次断开重连，状态序号重置 |
| 21:23～21:31 | 重启导航，未使用旧图。现场连续更换目标。21:25:13 时间前跳约 457 ms 后触发里程计锁停，21:25:45 又回跳约 515 ms。21:27:15 USB 移除，按要求停止串口，随后关闭导航 |
| 21:33～21:34 | 重新从空白地图启动。21:33:55 点目标后，一段 12 s 采样中有 601 帧命令、600 帧状态，482 帧为运动命令。前后目标的起始位姿从约 (0.16, −0.03) m 变到 (−0.55, −0.14) m，位姿变化原因未确认，不能据此判定自主行驶成功 |
| 21:34～21:37 | 21:34:32 主机回跳约 697 ms 后再次锁停。21:34:37～21:34:41 串口中断。重连后一次 6 s 统计写 9,096 字节、读 11,496 字节，对应 300 帧零速命令、300 帧反馈和 6 对同步帧。现场此时只看 `Target_V`，锁停时其值应为零 |
| 21:39～21:45 | 两次触发姿态或高度暂停，随后恢复。21:41 开始编译小陀螺超时修改。21:45:13 导航相关进程退出，未保存最后一轮地图 |

## 5. 已验证的项目与保留文件

### 5.1 测试边界

| 检查 | 结果 |
| --- | --- |
| [投影与点云测试](log/test_2026-12-17_21-20-13/mid360_mapping/stdout.log) | 12 项 C++ 测试通过。覆盖地面与台阶、遮挡、噪声、移动原点、边界、抬车、体素对齐和障碍清除 |
| [串口测试](log/test_2026-12-17_21-20-13/navigation_serial/stdout.log) | 5 项虚拟串口测试通过。覆盖只读、监视器、受限速度、反馈异常和里程计时间异常。测试使用伪终端，不涉及车轮 |
| 录制与回放 | 在隔离的 ROS 域 94 做过点云和 IMU 回放、地图保存重载、配套点云重定位、近目标和阻挡检查。结果仅代表离线条件，实车使用域 86、`ROS_LOCALHOST_ONLY=1` |
| [最后一次构建](log/build_2026-12-17_21-41-45/fake_vel_transform/command.log) | `fake_vel_transform` 编译和安装成功。上述 17 项测试早于这次修改，未覆盖新增的自旋超时逻辑 |
| 关停复查 | 21:45 最后一轮 launch 中除 RViz 外的 20 个进程正常结束。早期临时采集目录曾随重启丢失，优先使用工作区内保留的记录 |

### 5.2 地图清单

下表按现存文件重新统计。每个目录都有 `map.yaml` 和 `map.pgm`，占用格只计原始 PGM 中灰度为 0 的格子。PCD 点数取自文件头，并核对了二进制数据长度。表中地图均为阶段性样图，未作为最后一轮的先验地图。

| 目录 | 占用格 | PCD 点数 | 用途或限制 |
| --- | ---: | ---: | --- |
| [19:13 静止采集](maps/mid360_static_20261217_191330/) | 2,173 | 无 | 首批局部样图，含预览 |
| [19:34 建图](maps/mid360_20261217_193431/) | 2,488 | 无 | 二维保存验证 |
| [20:07 回放数据](maps/mid360_replay_partial_20261217_200703/README.md) | 2,631 | 34,992 | 约 9 s 静止回放，独立原点 |
| [20:18 检查点](maps/mid360_checkpoint_20261217_201849/) | 5,827 | 无 | 建图中途留存 |
| [20:43 导航前](maps/mid360_before_nav_20261217_204307/) | 6,405 | 无 | 切换入口前留存 |
| [20:49 在线导航](maps/mid360_live_nav_20261217_204939/) | 5,141 | 90,593 | 在线配套保存 |
| [20:53 旧位置](maps/mid360_drive_20261217_205354/) | 7,297 | 178,932 | 受搬车和历史障碍影响，保留用于查错 |
| [21:00 新位置](maps/mid360_new_location_20261217_210039/) | 1,990 | 77,005 | 从新位置重新初始化的局部静态图 |

原始 `src/pb2025_sentry_nav/point_lio/PCD/scans.pcd` 有 12,306,023 个点，已备份为 `backup/scans_before_mapping_20261217_194443.pcd`。两份文件均为 393,792,991 字节，SHA-256 一致。

`5ca5d85b0ee15b9726df3ecd246628337eda8bf5c72005d0fcf86636fd0da9c3`

## 6. 早期环境适配与编译问题

对照 [snapshots](snapshots/) 下的 `sentry_nav_mapping_for_minipc_20261217_155406.tar.gz` 和 `navigation_serial_for_minipc_20261217_160436.tar.gz`，可以确认以下差异。两份快照早于本轮建图，覆盖多个阶段，无法逐项确定修改人。

| 项目 | 遇到的问题与当前处理 |
| --- | --- |
| 雷达网络与驱动 | 两套配置原来分别指向 192.168.1.146 和 192.168.1.119，现统一为 MID360 的 192.168.1.109。主机 `enp100s0` 使用 192.168.1.50/24。独立驱动入口改为 20 Hz 和 `front_mid360`，实车使用 `xfer_format=4` |
| 动态库和退出异常 | 迁移后 SDK 查找路径、`/opt/MVS` 自带旧 libusb 和 spdlog 版本冲突影响加载或退出。Livox SDK 随驱动安装，运行时路径使用 `$ORIGIN`。实车启动时过滤 MVS 库目录，只有 Livox 进程预加载 SDK 并关闭外部文件日志。早期 Point-LIO 出现退出码 127，驱动、地形节点和组件容器也有退出异常，最后一轮这些实车节点正常退出 |
| ROS 启动与显示 | 修正部分文档的旧用户路径，启动条件改用 `UnlessCondition`，把实车模型交给 `sentry_swurdf_description`，区分仿真与实车的扫描输入、静态变换和启动等待。两份已有 RViz 配置增加原始 MID360 点云显示。README 的仿真示例仍含旧路径和域 90，实车以文首环境为准 |
| USB 串口发现 | `port=auto` 按 sysfs 中的 VID/PID `0483:5740` 匹配，可按序列号或 `/dev/serial/by-id/` 固定。启动时规范十六进制参数，保留前导零。打开设备时设置 DTR/RTS，断线每 500 ms 重试，2 s 无合法帧时重连。现场板卡序列号 `315B36743033` |
| 编译和依赖 | [串口编译日志](log/build_2026-12-17_17-21-49/navigation_serial/stderr.log)显示 `std::max(int, long)` 类型不匹配，改用明确的整数参数。[扫描节点编译日志](log/build_2026-12-17_19-48-40/sensor_scan_generation/stderr.log)显示四元数取负在 `-Werror` 下编译失败，改为 `rotation *= -1.0`。两处均已重新构建。small_gicp 依赖可用本机 `-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP="$HOME/small_gicp"` |

## 7. 下一轮优先排查

1. **先对齐同一条命令。** 用 `nav_monitor --hex` 的负载序号对照下位机 `Navigation_RxCommand.seq`、`Navigation_LinkStats` 和 `Navigation_CommandStatus`。序号在变且 `mode=0/2` 时，目标为零符合协议。若主机发 `mode=1` 且接收序号不变，再查 USB 接收、解包和 CRC。
2. **目标非零时沿电控执行过程核对。** 同步记录 `MiniPC_RxPacket.Target_V`、选控后实际采用的速度、各轮目标转速、电机输出和实测轮速。重点核对 m/s 与 mm/s 转换以及浮点转整数的位置。第 23232 号样本两个分量绝对值均小于 1，若提前取整会变成 0。这是待验证的假设。
3. **单独复查时间和 USB。** 对照主机校时事件、里程计时间差、板端复位原因及 USB 枚举记录。串口的 `/navigation_serial/time_offset_ms` 表示板端与主机的时间差，无法消除 ROS 系统时钟跳变。
4. **再验证几何与行驶。** 在同一场地水平静止初始化，独立核对云台正方向、零位、实车直行方向和雷达偏航。确认底盘反馈可信后，再由现场人员单次点选空闲区目标，核对路径、位姿和到点结果。小陀螺需单独验证转速方向、超时清零和停止行为。

本次整理只新增交接文档，保留原有 TF 文件、源码、历史地图和日志，未重新启动导航、下发解锁或运动指令。
