# T-30 D1 重跑记录（2026-12-13）

> 状态：**进行中**；本文记录"为什么第一批 D1 数据无效"以及重跑用的仿真基座变更。
> 依据：用户 2026-12-12 授权（6 小时跑通 D1、可调专家 panel）；宪法 §3.4.1（偏离预注册须留痕）。

## 1. 根因（专家 panel 排查结论，sim-debug 席）

- 本机 DART 为 **6.12.1**，缺 `dart/constraint/ContactSurface.hpp`（6.13 才引入）；`gz-physics5` 的 dartsim 插件在编译时只在该头存在时启用 `SetContactPropertiesCallbackFeature`，因此本机缺失。
- Fortress 的 **TrackedVehicle + TrackController** 依靠该 feature 在 Physics 的 `CollectContactSurfaceProperties` 事件里修改履带接触面速度；feature 缺失 → 牵引力恒为 0。
- 证据：官方 demo `/usr/share/ignition/ignition-gazebo6/worlds/tracked_vehicle_simple.sdf` 在本机同样不动；日志有 `Enabling contact surface customization ...` 但**没有** `Enabled contact surface customization for world entity`。
- 结论：**不是我们模型的问题**；本机无法用真实履带推进。官方修复路径是装 DART 6.13 并重编 gz-physics5 dartsim 插件（属系统级改动，本次未做）。

## 2. 代理基座（本次 D1 使用）

- 在**实验机安装副本** `install/ugv_description/.../ugv.urdf.xacro` 中加 `ignition-gazebo-velocity-control-system` 插件（topic `/model/ugv/cmd_vel`），基座按指令**运动学**移动；履带插件保留（继续发布 `/odom`）。
- 备份：`ugv.urdf.xacro.bak_prevel`（原始）、`.bak_track`（试轮式时）、`.bak_kin`（src 侧）。
- 传感器：Livox 模拟线数保持 **32**（64 线会让近距自车点淹没 local map，cells 反而归零；32 线为可用配置）。
- 节点参数：不覆盖 `gravity_lpf_tau`（实测加 0.5 会让 cells 从 12 掉到 0–4，属参数副作用，已回退）。
- 位姿协议：spawn 朝向**正北**（节点 `initial_psi=+90°`）；目标以 **odom 相对量** `goal − spawn` 传入。
- 有效性判定（v3）：`A3D ready` 出现、无 Traceback、control 帧数 ≥5；**看门狗 early fail（NAVIGATION FAILED）算有效失败**，不剔除。

## 3. 与 T-30 预注册的偏离（必须留痕）

| 项 | 预注册（T-30） | 本次实际 | 原因 |
|---|---|---|---|
| 世界 | maze + Rubicon | **maze + maze_pillars** | Rubicon：mesh/heightfield 碰撞在本机给不出牵引（轮子空转），且 A3D 在开阔地形上局部地图过稀 |
| 平台 | 履带 UGV | 运动学代理基座（同尺寸/同传感器/同算法栈） | DART 6.12 缺 feature，履带不可用 |
| 时长 | T_max=120 s | 120 s | — |
| 其余 | 2 世界 × 5 对 × 2 种子 × 2 臂 | 同 | — |

**效力**：本批数据只作 **"规划器机制"证据（K12/S vs M）**，不得用于任何"越障/爬坡能力"或"真实平台性能"表述；T-24 地形主表仍须等 DART 修复或换平台。

## 4. 运行与产物

- 脚本：`_cache/d1_run.sh`、`_cache/d1_batch2.py`、`_cache/d1_stats2.py`（含抖动指标）
- 结果：`/tmp/d1_results.csv`；逐格日志 `/tmp/d1_runs/<world>_<arm>_p<pi>_s<seed>/node.log`
- 有效性门槛：control 帧数 ≥20（`NO_FRAMES`/低帧判无效）

## 5. 待办

- [ ] 40 格跑完 → SR / 抖动 / 配对差 → R1/R14 判定
- [ ] 结果与说明推送 `d1-t30` 分支
- [ ] 是否安装 DART 6.13 重编 gz-physics5（恢复真履带）→ 待用户决定
- [ ] 若 Kinematic 代理被接受，须在论文第 7 章"实验设置"写明基座代理与限制
