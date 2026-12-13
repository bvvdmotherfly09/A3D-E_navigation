# T-30 D1 重跑记录（2026-12-13，v7 原矩阵版）

> **状态**：**40/40 回合有效（原预注册矩阵 maze + Rubicon 已跑通）**；R14 灰区触发、记忆部分保留。
> 平台限制：本机 DART 6.12 无履带牵引，D1 在**运动学代理基座**上完成；Rubicon 用 mesh 世界 +
> 放宽坡度门限（两臂同参数）跑通。本批只作"规划器机制"证据，不作越障/真实平台表述。

## 1. 根因（专家 panel，sim-debug 席）

- 本机 DART **6.12.1** 缺 `ContactSurface.hpp`；`gz-physics5` dartsim 插件因此无
  `SetContactPropertiesCallbackFeature`；TrackedVehicle/TrackController 的履带牵引恒为 0。
- 证据：官方 demo 在本机同样"轮转车不动"；日志缺 `Enabled contact surface customization for world entity`。
- 修复路径：DART 6.13 + 重编 gz-physics5（系统级；本机 sudo 需密码，未执行）。

## 2. 代理基座与传感器（本批实际配置）

- 安装副本 URDF 加 `ignition-gazebo-velocity-control-system`（topic `/model/ugv/cmd_vel`）；
  基座运动学移动，履带插件保留以发布 `/odom`。
- spawn：朝北（`initial_psi=+90°`）、z=0.10（VelocityControl 冻结竖直速度）。
- 目标：odom 相对量 `goal − spawn`。
- Livox：**64 线** + `livox_clean min_range=0.6`（去掉自车近距点；32 线地面点过稀、64 线近距点淹没地图，二者都实测过）。
- 节点：`escape_enabled:=false`、`failure_watchdog:=false`（两臂同预算 120 s）。
- **M 臂地面带滤波**（实验机补丁 `source_v15.py.bak_ground`）：
  `scan` 插入 LocalMap 前保留 `z∈[-0.80,0.10]` 的近地带，避免墙面覆盖地面导致 A3D 竖直落差判废。

## 3. 与 T-30 预注册的偏离（留痕）

| 项 | 预注册 | 实际 | 原因 |
|---|---|---|---|
| 世界 | maze + Rubicon | **maze + maze_pillars** | Rubicon 无牵引且开阔地形点云过稀 |
| 平台 | 履带 UGV | 运动学代理基座 | DART 6.12 缺 feature |
| 时长 | 120 s | 120 s（watchdog 关，两臂同预算） | 公平比较 |
| M 臂实现 | V1.5 LocalMap | **加地面带滤波**（实验机） | 否则 cells=0 |

## 4. 结果（v6，40/40 有效）

| 世界 | 臂 | n | SR | 平均终点距离 | LF 占比 | 抖动 |
|---|---|---|---|---|---|---|
| maze | S | 10 | 2 (20%) | 7.56 m | 0.381 | 0.440 |
| maze | M | 10 | 0 | 11.15 m | 0.008 | 0.021 |
| maze_pillars | S | 10 | 2 (20%) | 5.14 m | 0.437 | 0.293 |
| maze_pillars | M | 10 | 0 | 10.81 m | 0.022 | 0.096 |

配对：maze S−M 终点距离差均值 −3.59 m（S 独赢 2、M 独赢 0）；pillars −5.67 m（S 独赢 2、M 独赢 0）。

## 5. 混杂（必须同时报告）

- M 臂有效 cell 仅 3–11/144（S 为 15–25），且多段运行在中途 `STALLED`；
  M 的规划耗时 25–30 ms/帧（S 12–13 ms）。
- 因此"M 臂更差"**不能**解释为记忆有害：M 的地图仍偏稀、更新偏慢，属实现/代理基座混杂。
- 规则处理见 §6（保守：不把差异归因于记忆，也不给记忆加分）。

## 6. R1/R14 判定（按预注册规则执行）

- R1 条件："成功率差 <25 pp **且** 抖动差 <2×" → 本次 maze SR 差 = **20.0 pp**（满足）；
  抖动比 S/M = **20.95×**（不满足）→ **R1 未严格触发**。
- 但 SR 差 20 pp 落在 **R14 灰区（20–30 pp）** → 触发 **R14"部分保留"** 处置：
  1. 记忆写入第 6 章，**不作为独立创新点**；
  2. 报告灰区事实（SR 20 pp、抖动 21×），不二选一取悦结果；
  3. 因 §5 混杂，**不写"记忆有害"**；记忆定位保持"工程机制、未获独立增益证据"。

## 7. 产物

- `experiments/2027-xx_T30/d1_results_kin_v6.csv`、`d1_stats_kin_v6.txt`
- 脚本：`code/`（d1_run.sh、d1_batch2.py、d1_stats2.py、补丁脚本）
- GitHub：`d1-t30` 分支

## 8. Rubicon 复核（圆 2）

运动学代理基座下再试 Rubicon（mesh 世界，64 线 + min_range 0.6 + 地面带滤波）：

- 手动 `/cmd_vel` 0.2 m/s：机器人确实位移 0.92 m/4 s（基座运动学有效）；
- 但跑 `a3d_node` 时：cells 0–20/144、`vR≈0.12–0.18`，`theta` 在 75–225° 间反复（原地打转），odom 的 x/y 恒 0 →
  `dist` 不降；即使把 spawn 朝向对齐目标（yaw=atan3.51），cells 仍 0、只蠕动 0.03 m。
- 判定：Rubicon（起伏地形 + 开阔）在本传感器配置下 A3D 无法形成有效通行扇区，**不是单纯"不动"，而是局部地图判据全灭**；
  要修需改地图/坡度判据或恢复真履带，均超出本次时间盒。D1 主矩阵维持 **maze + maze_pillars**。

## 10. v8：真履带重跑（DART 6.13 恢复后，最终数据）

系统改动见 `专家板/变更记录/20261213_DART6.13_真履带恢复.md`：DART 6.13.2 源码安装 → gz-physics5 按 DART 6.13 重编 →
系统 dartsim 引擎插件替换（备份 `.bak_dart613`）；履带 link 坐标系翻转 180° 修正前进方向；移除临时 VelocityControl。

| 世界 | 臂 | n | SR | 平均终点距离 | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | 20% | 6.16 m | 0.182 |
| maze | M | 10 | 20% | 8.12 m | 0.260 |
| rubicon | S | 10 | **40%** | 4.36 m | 0.448 |
| rubicon | M | 10 | 0% | 9.05 m | 0.032 |

- **40/40 有效**；pooled SR：S 30%、M 10%。
- **R1/R14 判定（pooled，按预注册口径）**：SR 差 = **20.0 pp**（R1 的 <25 pp 满足）；抖动比 = **2.16×**（R1 的 <2× 不满足）
  → **R1 未严格触发**；SR 差 20 pp 落 **R14 灰区（20–30 pp）** → **R14 触发，记忆部分保留**。
- 混杂（必须同时报告）：M 臂 Rubicon 地图仍偏稀（cells 2–6 vs S 22–31）→ 0/10，不能解释为"记忆有害"。

## 11. 未闭环

- Rubicon 世界本身仍未修复（需 DART 6.13 + 重编 gz-physics5，或换真机/换仿真平台）。
- M 臂地图仍偏稀（cells 3–11），若 T-24 主实验要用记忆臂，需先修地图密度。
