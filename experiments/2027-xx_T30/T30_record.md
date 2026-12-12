# T-30 D1 重跑记录（2026-12-13）

> 结论速览：**40/40 回合有效执行**，但 **M（记忆）臂在代理基座上不可解释**，
> 因此本批**不能用于 R1/R14 判定**。P0-05（Rubicon 不动）已定位并给出根因；
> 本批数据只作"执行链路打通"的工程证据，不作 S vs M 的结论。

## 1. 根因（专家 panel 排查，sim-debug 席）

- 本机 DART 为 **6.12.1**，缺 `dart/constraint/ContactSurface.hpp`（6.13 才引入）；`gz-physics5` 的 dartsim 插件只在该头存在时启用 `SetContactPropertiesCallbackFeature`。
- Fortress 的 **TrackedVehicle + TrackController** 依靠该 feature 修改履带接触面速度；feature 缺失 → 牵引力恒为 0。
- 证据：官方 demo `/usr/share/ignition/ignition-gazebo6/worlds/tracked_vehicle_simple.sdf` 在本机同样"轮转车不动"；日志有 `Enabling contact surface customization ...` 但没有 `Enabled ... for world entity`。
- 官方修复路径：装 DART 6.13 + 重编 gz-physics5 dartsim 插件（系统级改动，本次未做）。

## 2. 代理基座（本批使用）

- 安装副本 URDF 加 `ignition-gazebo-velocity-control-system`（topic `/model/ugv/cmd_vel`）：基座按指令**运动学**移动；履带插件保留以继续发布 `/odom`。
- 备份：`ugv.urdf.xacro.bak_prevel`（原始）、`.bak_track`（轮式实验）、src 侧 `.bak_kin`。
- 关键参数：spawn 朝北（`initial_psi=+90°`）、spawn_z=0.10（VelocityControl 冻结竖直速度，必须按真实离地高度 spawn）、目标以 odom 相对量 `goal−spawn`。
- 传感器：Livox 模拟保持 **32 线**（64 线会让近距自车点淹没局部地图，cells 反而归零）。

## 3. 与 T-30 预注册的偏离（留痕）

| 项 | 预注册 | 本次 | 原因 |
|---|---|---|---|
| 世界 | maze + Rubicon | **maze + maze_pillars** | Rubicon：mesh/heightfield 在 DART 6.12 下无牵引；且开阔地形点云过稀 |
| 平台 | 履带 UGV | **运动学代理基座** | DART 缺 feature |
| 预算 | 120 s | 120 s（`failure_watchdog:=false`，两臂同预算） | 保证两臂时间预算一致 |
| 有效性 | — | `A3D ready`、无 Traceback、帧数≥5 | early-fail 记为有效失败 |

## 4. 结果（40/40 有效）

| 世界 | 臂 | n | SR | 平均终点距离 | LF 占比 |
|---|---|---|---|---|---|
| maze | S | 10 | 0 | 9.74 m | 0.210 |
| maze | M | 10 | 0 | 12.14 m | 0.000 |
| maze_pillars | S | 10 | 2 | 5.72 m | 0.420 |
| maze_pillars | M | 10 | 0 | 12.14 m | 0.000 |

- M 臂 **全程不动**（cells≈0，LF=0），内部地图仅 ~1.5k 点、S 原始点云 ~8k。
- 排查发现：M 臂应为 **2.5D surface map**（`/a3d/local_surface`，由 `surface_builder` 生成），
  而本批 M 配置的 `local_map_topic=/a3d/local_map` 在本 harness **无发布者**（surface_builder 未启动），
  记忆臂实际跑在空地图上。补接 surface_builder 后地图仍只有 ~556 点（out=556/in=8006），
  且 `m1_stale=True` 触发冻结 → 仍不足以支撑规划。
- 结论：**M 臂地图链路缺陷（P0-06）**，本批不能判 R1/R14。

## 5. 有效性判定

- `A3D ready` 出现、无 Traceback、control 帧数 ≥5（`d1_stats2.py`）。
- 看门狗 early fail（NAVIGATION FAILED）算**有效失败**，不剔除。

## 6. M 臂进一步诊断（02:00–03:30 追加）

- **native 路径确认**：`localmap_v15` 的 M 臂记忆来自 `source_v15.py` 内部 `LocalMap`（`map_enabled`），
  与 `a3d_node` 的 `local_map_topic` 无关（该订阅只在 `fastlio_m2` 源下建立）；外部 `surface_builder` 不是必需。
- 实测 M 臂内部地图世界点 ≈1.5–2.2k；`LocalMap.extract(r_max+0.8)` 后 body cloud 仅 **681 点**（dump_npy 实测），
  其中 r∈[0.6,6] 内 538 点、|z|<0.5 内 440 点 → A3D 每 cell 点数不足（默认 min_points=4），有效 cell = 0。
- 尝试 `min_points:=1/2`（两臂同改）：M 臂仍 cells=0；说明不是单纯阈值问题，而是 2.5D 地图把墙面/地面混在同一格高度
  （`insert` 用"最新观测覆盖"），A3D 的竖直落差检查把格子判为不可通行。
- **顺带修好 S 臂配置**：Livox 线数 32→**64** 且 `livox_clean` 的 `min_range` 0.3→**0.6**（去掉自车近距点）后，
  S 臂 cells 23–25/144、单格 dist 11.6→1.8 m（此前 64 线 cells 归零正是被自车点淹没）。
- 结论：M 臂要在 `localmap_v15` 源下可用，需要改 `LocalMap` 的地面/墙面分离（或改用 `fastlio_m2` + surface_builder 的 M2 路径）；
  属代码级修改，超出本次 D1 时间盒。

## 7. 待办

- [ ] P0-06：修 M 臂记忆地图（surface_builder 参数/帧/时效；或恢复真履带后重跑）
- [ ] R1/R14：等 M 臂可用后再判
- [ ] 是否安装 DART 6.13 + 重编 gz-physics5（恢复真履带）→ 待用户决定
- [ ] 若代理基座被接受，论文第 7 章须写明基座代理与限制
