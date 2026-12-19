# Source this file in both terminals. Loading it never sends vehicle commands.
cd "$(dirname "${BASH_SOURCE[0]}")" || return 1
source /opt/ros/humble/setup.bash || return 1
source install/setup.bash || return 1
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1

nav_topics() {
  local topics
  printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s\n' "${ROS_DOMAIN_ID:-0}" "${ROS_LOCALHOST_ONLY:-0}"
  topics=$(ros2 topic list --no-daemon --spin-time 1) || return
  printf '%s\n' "$topics"
  if ! grep -Eq '/(navigation_serial/status|odometry|terrain_map|livox/lidar|cmd_vel)$' <<< "$topics"; then
    printf '%s\n' '未发现实车话题。请确认启动终端仍在运行，并核对启动日志中两个 ROS 环境变量。' >&2
  fi
}

nav_status() {
  timeout 6 ros2 topic echo /navigation_serial/status --once --no-daemon --spin-time 1 ||
    printf '%s\n' '未收到串口反馈，请用 nav_topics 核对 ROS 域和话题。' >&2
  timeout 6 ros2 topic echo /cmd_vel --once --no-daemon --spin-time 1 ||
    printf '%s\n' '未收到速度请求。独立建图或没有活动目标时可能没有速度消息。' >&2
}

nav_monitor() {
  ros2 run navigation_serial serial_monitor "$@"
}

nav_save() {
  ros2 run pb2025_nav_bringup save_map "$@"
}

printf '%s\n' 'MID360 实车操作 · ROS 域 86 · 仅本机。启动和查看话题的终端都要加载 nav_console.bash。' \
  'nav_topics 查看当前域和话题，绕过 ROS 2 后台缓存。' \
  'nav_status 查看下位机反馈和导航速度。' \
  'nav_monitor 对照请求、串口写入和底盘反馈。加 --hex 查看原始帧。' \
  'control 模式下云台可自动旋转。停车请取消目标并向 /cmd_spin 发送 0.0，紧急情况用硬件急停。' \
  'PB 建图时停车后执行 nav_save，保存 YAML、PGM 和定位 PCD。'
