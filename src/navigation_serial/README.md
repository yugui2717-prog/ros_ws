# navigation_serial

RMUL 2027 导航侧 USB CDC 串口协议 ROS 2 包。实现 `navigation_serial_protocol.md`
规定的 `A5 5A` 帧格式、CRC16-CCITT-FALSE、导航命令/状态帧、时间同步、流式拆包粘包解析、
命令超时归零。

## 功能

- 串口：USB CDC 虚拟串口（STM32H723xx，默认 USB VID:PID `0483:5740`），8N1，默认 115200。
  - `port: "auto"`（默认）：每次打开/重连时扫描 `/sys/class/tty/ttyACM*`，通过 sysfs 匹配
    父 USB 设备的 VID/PID（和可选的序列号），因此下位机插在 miniPC **任意 USB 口**、
    被分配成任意 `/dev/ttyACMx` 都能自动识别，不依赖固定端口或 udev 规则。
  - 也可手动指定 `port`（如 `/dev/ttyACM0` 或 `/dev/serial/by-id/...`）关闭自动发现。
- 订阅 `/cmd_vel`（`geometry_msgs/Twist`），默认 50 Hz 发送 type 01 导航命令。
- 超过 `vel_timeout_ms`（默认 300 ms）没收到 `/cmd_vel`，自动发送 IDLE 零速命令。
- 发布下位机 type 02 状态到 `navigation_serial/status`（`navigation_serial/msg/ChassisStatus`）。
- 每秒发送 type 03 时间同步请求，type 04 响应计算 `device_ms - host_ms` 发布到
  `navigation_serial/time_offset_ms`（`std_msgs/Int64`）。
- 主机只发 IDLE 和 VELOCITY，不提供软件急停或解锁服务。下位机的状态位及错误码仍原样上报。
- 自动拒绝 NaN/Inf，限制速度范围 `|vx|,|vy| <= 3 m/s`、`|wz| <= 6 rad/s`。
- 支持任意拆包和粘包；CRC 错误、格式错误、非法版本自动重同步。

## 断线自动恢复（下位机烧录/重启）

下位机烧录代码时会频繁复位并重新枚举 USB CDC，节点按以下机制自动恢复，无需重启节点：

- 读/写返回 `EIO`、`ENODEV`、`ENXIO`、`EPIPE` 等错误，或 `poll()` 检测到 `POLLHUP`
  （USB 拔出/复位）时，立即关闭 fd、清空协议解析缓冲，进入重连流程。
- 链路看门狗：已打开端口后超过 `link_timeout_ms`（默认 2000 ms）没有收到任何合法帧，
  判定链路失效，主动关闭并重新扫描/打开（覆盖 USB 未上报 hangup 或固件静默卡死的情况）。
- 断线后每 `reconnect_interval_ms`（默认 500 ms）重新扫描并尝试打开；每次重连都会重新解析
  `/dev/ttyACMx` 编号，所以重启后端口号变化也能连上。
- 重连成功后自动清空旧解析状态、重新发送时间同步请求，并恢复 50 Hz 命令发送。
- 写操作处理非阻塞 `EAGAIN`/部分写入；持续写失败会触发重连，不会阻塞 ROS 定时器。
- 打开 CDC 设备后配置 raw 8N1、清空收发缓冲，并尽力拉高 DTR/RTS（部分 STM32 CDC 固件
  需要主机置位 DTR 才开始发包）。

多台下位机同时匹配 VID/PID 时，优先保持上一次成功通信设备的序列号；可用 `usb_serial`
参数精确指定（对应 `/sys/.../serial`，或 `ls -l /dev/serial/by-id/` 中的序列号）。

## 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select navigation_serial
source ~/ros_ws/install/setup.bash
```

## 运行

```bash
ros2 launch navigation_serial navigation_serial.launch.py
```

默认即 `port:=auto`、`usb_vid:=0483`、`usb_pid:=5740`。参数文件：
`config/navigation_serial.yaml`。

常用覆盖参数：

```bash
ros2 launch navigation_serial navigation_serial.launch.py \
  cmd_vel_topic:=/cmd_vel \
  reconnect_interval_ms:=500 \
  link_timeout_ms:=2000

# 指定单台下位机（多板卡时）
ros2 launch navigation_serial navigation_serial.launch.py \
  usb_serial:=315B36743033

# 手动固定设备路径（关闭自动发现）
ros2 run navigation_serial navigation_serial_node --ros-args \
  -p port:=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_315B36743033-if00 \
  -p baud:=115200 \
  -p cmd_vel_topic:=/cmd_vel \
  -p publish_rate_hz:=50.0 \
  -p spin_flag:=false \
  -p closed_loop_flag:=false
```

### 实车控制模式

PB 启动入口的 `serial_mode:=control` 设置 `guard_feedback=true` 和 `max_odom_age_ms=350`，
串口合成平移限速 0.50 m/s，角速度限速 0.50 rad/s，速度超时 150 ms。实车 `gimbal_only:=true` 时合成平移限速为零。
按当前固件的接口，平移分量沿 odom 固定轴，wz 单独控制云台。历史协议文档称平移沿云台轴，切换固件时须核对。命令字节布局和 CRC 保持不变。
状态异常、反馈超过 200 ms、下位机报告急停、里程计过期或时间戳超前超过 50 ms 时发 IDLE 并丢弃缓存。
恢复后只接收新命令，不需要手动解锁。未取消的导航目标可能继续生成新速度。
断线期间依靠下位机独立处理停车，紧急情况使用硬件急停。

单独启动本包默认不开启反馈和里程计检查，限幅和超时值也与 PB 实车入口不同。
`receive_only=true` 时不订阅速度，不发送命令或时间同步帧。

协议 v1 的命令负载偏移 16（整帧偏移 22，从 0 开始）为 `mode`。
在 [protocol.hpp](include/navigation_serial/protocol.hpp) 中，`Command` 默认使用 `kModeIdle=0`，三个速度分量均为零。
[sendCommand()](src/navigation_serial_node.cpp) 仅在有效命令限幅后至少一个分量绝对值大于 1e-5 时改用 `kModeVelocity=1`。
当前固件收到合法 IDLE 也会刷新看门狗。反馈 `status` 的 bit1 表示命令超时，和命令的 `mode` 属于不同帧。
双向模式的 `TX #` 日志记录完整写入和最近一次反馈，`seen=0` 表示还未收到反馈。
若有非零速度被拒绝，检查 `Rejected cmd_vel` 和对应的状态、错误码、反馈序号及里程计采样时间差。

查看下位机状态：

```bash
ros2 topic echo navigation_serial/status
ros2 topic echo navigation_serial/time_offset_ms
```

## 查看主机实际写入的命令

在同一 ROS 域开另一个终端。下面的监视器只订阅话题，不占用串口，也不发送命令。

```bash
ros2 run navigation_serial serial_monitor
ros2 run navigation_serial serial_monitor --once --hex
```

每行依次显示最近的 `/cmd_vel` 请求、主机写入的 TX 帧和 `/navigation_serial/status`
反馈。三项独立采样，速度顺序为 vx、vy、wz，单位为 m/s、m/s、rad/s。
TX 中的序号取自命令负载，当前发送模式为 IDLE（空闲）和 VELOCITY（速度）。监视器也可识别历史记录中的模式 2。
`--hex` 显示对应的 30 字节原始帧。下位机返回的状态序号独立递增，不对应 TX 序号。

双向模式在完整写入 type 01 命令后发布 `/navigation_serial/tx_frame`
（`std_msgs/msg/UInt8MultiArray`，SensorData QoS）。只读模式不发布此话题。
监视器检查长度、帧头和 CRC，持续运行时按模式和状态变化抽样打印。
主机写入成功后还需结合下位机命令接收、底盘反馈和里程计判断是否执行。

主要参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `port` | `"auto"` | `"auto"` 按 VID/PID 自动发现；也可填固定设备路径 |
| `usb_vid` / `usb_pid` | `"0483"` / `"5740"` | 自动发现匹配的 USB VID/PID（空字符串表示不限制） |
| `usb_serial` | `""` | 可选 USB 序列号过滤，多台下位机时固定某一台 |
| `reconnect_interval_ms` | `500` | 断线后重新扫描/打开的最小间隔 |
| `link_timeout_ms` | `2000` | 无合法帧看门狗超时，超时后关闭并重连 |
| `baud` | `115200` | CDC 线路编码参数，保持协议默认 115200 8N1 |

## 帧格式校验

CRC16-CCITT-FALSE 参数：`poly=0x1021`、`init=0xFFFF`、不反转、`xorout=0`。
标准向量 `"123456789"` 结果应为 `0x29B1`。命令负载固定 22 字节，状态负载固定
30 字节，时间同步负载固定 8 字节，全部小端序。

## 目录

- `include/navigation_serial/protocol.hpp`、`src/protocol.cpp`：纯协议层和流式解析器
- `src/navigation_serial_node.cpp`：USB CDC 自动发现、串口 I/O、断线重连、ROS 2 话题、限幅和超时归零
- `msg/ChassisStatus.msg`：状态消息
- `launch/navigation_serial.launch.py`、`config/navigation_serial.yaml`
