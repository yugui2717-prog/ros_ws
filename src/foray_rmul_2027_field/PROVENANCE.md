# 来源与本地接入

本包原样复制自：

- 仓库：https://github.com/ZQU-Foray/diesel_simulation.git
- 提交：`ecd3997`（2026-10-28）
- 路径：`src/foray_rmul_2027_field`
- 复制日期：2026-12-09

仅在 CMake 安装规则中补充了上游 `THIRD_PARTY_NOTICES.md`。
场地坐标为西南内场角 `(0,0)`，地面约 `z=0`；官方占据地图和 PCD 均使用该坐标系。

`maps/rmul_2027/rmul_2027.pcd` 与 `manifest.yaml` 来自同一上游提交的
`foray_simulation_bringup/map/rmul_2027/`；已校验 PCD/PGM 的 SHA256 与清单一致。
