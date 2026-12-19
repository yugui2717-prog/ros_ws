# MID360 实车 TF 链

```text
map
└── odom                                    （SLAM 静态重合，已有地图由 small_gicp 发布）
    ├── camera_init                         （loam_interface 静态发布，Z = +0.31 m）
    └── base_footprint                      （sensor_scan_generation 动态发布）
        └── base_link
            └── sentry_base_link
                └── sentry_gimbal_link      （云台相对底盘的偏航角）
                    └── gimbal_yaw
                        ├── front_mid360    （雷达）
                        │   └── mid360_imu  （内置 IMU）
                        └── gimbal_yaw_fake （仅导航时由 fake_vel_transform 发布）
```

- Point-LIO 通过 `/aft_mapped_to_init` 和 `/cloud_registered` 提供 `camera_init` 下的位姿和点云。实车关闭 Point-LIO 自身的 TF 广播。
- `loam_interface` 给已配准点云补一次 IMU 离地高度，输出 `odom` 下的 `/registered_scan`。导出 PCD 使用同一变换。
- 地形节点使用 `/odometry`，其子坐标系是 `gimbal_yaw`。扫描转换使用扫描时刻的 `odom → base_footprint`。没有有效云台反馈时请检查串口与 TF。
- 在线建图时 `slam_toolbox.transform_publish_period=0.0`，只有静态发布器负责 `map → odom`。已有地图定位时只由 small_gicp 提供该变换。
