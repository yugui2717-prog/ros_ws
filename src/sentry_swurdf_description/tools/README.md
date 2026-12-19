# 可动 URDF 重建工具

这些脚本只用于从保留的原始 `urdf/sentry.urdf` 重新生成
`urdf/sentry_movable.urdf`，**不是运行 `move_demo.launch.py` 的必需文件**。

## 一键重建

```bash
python3 tools/rebuild_movable.py --overwrite
```

- `--overwrite` 是必需的安全确认，因为脚本会重置当前生成的
  `sentry_movable.urdf` 和 `reference/*.json`。
- 执行前会把现有生成文件备份到系统临时目录下的
  `sentry_movable_rebuild_YYYYMMDD_HHMMSS/`。
- 原始 `urdf/sentry.urdf` 和 `meshes/` 永远不会被改写。
- 几何脚本依赖 `numpy`、`scipy`；ROS 2 Humble 下可安装：
  ```bash
  sudo apt install python3-numpy python3-scipy
  ```

## 执行顺序

`rebuild_movable.py` 按以下顺序调用，单独运行时也必须保持这个顺序：

1. `prepare_demo_base.py`：复制原始 URDF，重命名 feed/gimbal/sensors 基础关节，设置轴、limit 和基础 mimic；sensor 保持 fixed。
2. `split_swurdf_wheels.py`：根据 `data/sentry_components.json` 找出四个 M3508 的 231 个车轮零件。
3. `couple_swurdf_wheels_to_motors.py`：把车轮关节联到对应 M3508 电机输出轴。
4. `consolidate_swurdf_m3508_groups.py`：合并每个 M3508 的 21 个电机零件和 231 个车轮零件。
5. `attach_swurdf_m350800_upper_wheels.py`：把两个上部轮体挂到对应 M350800 输出 link。
6. `attach_swurdf_gm6020_2_pitch.py`：从 gimbal 中拆出 pitch 支架，并重新挂载两个 M350800 关节。
7. `attach_swurdf_gm6020_2_linkage.py`：建立曲柄、连杆和对应零件分组。
8. `attach_swurdf_m2006_inner_rotor.py`：只移动 M2006 内部拨弹转子，外壳留在 feed。
9. `attach_swurdf_m4310_feed_belt.py`：移动主动/从动带轮组，并建立 feed 对 M4310 的 1:1 mimic。

每个脚本都以自身位置定位包目录，不依赖 `/home/yugui/urdf_ws`。脚本中的零件
index 是 swURDF 导出顺序，只适用于本包保存的这一版 `sentry.urdf`；如果重新
从 SolidWorks 导出，不能直接假设这些 index 仍然有效。

## 校验

```bash
python3 tools/validate_package.py
```

该校验只使用 Python 标准库，检查三个 URDF 和 `sentry_gazebo.sdf` 的全部
mesh 是否包内存在、RViz 版本的 visual/collision 数量是否一致、关键
fixed/mimic 关系，以及 Gazebo 简化 collision、轮轴阻尼、link/joint/plugin
数量。完整 ROS TF、滑块行为和 Gazebo 渲染仍需分别用
`move_demo.launch.py` 与 `rmul_2025_sentry.launch.py` 检查。

## Gazebo 导出

```bash
python3 tools/export_gazebo_urdf.py
```

该命令从 `sentry_movable.urdf` 重新生成 `sentry_gazebo.urdf` 和
`sentry_gazebo.sdf`，不会改写原始 `sentry.urdf` 或 RViz 使用的
`sentry_movable.urdf`。导出逻辑包括根坐标重整、近似惯量、简化 collision、
轮轴阻尼和上装位置控制器；需要 `numpy`、`scipy` 与 Gazebo `gz sdf` 命令。

`launch/spawn_sentry.launch.py` 会在每次启动时生成临时 SDF，把 `model://`
mesh URI 转为当前安装目录的绝对路径。这是为规避 Fortress 6.18 对
`ros_gz_sim/create` 插入模型及中文文件名 URI 的解析问题；原始 SDF 仍保持
可迁移，不应把 `/home/yugui` 写死到模型文件中。
