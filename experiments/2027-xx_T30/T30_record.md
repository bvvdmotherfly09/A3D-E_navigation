# T-30 D1 重跑记录（2026-12-13，v9 最终版）

> **状态**：真履带 + 真值位姿/真值判定，**40/40 有效**；pooled SR：S 40% / M 0%（SR 差 40 pp）。
> R1（需 SR 差<25 pp）与 R14 灰区（20–30 pp）**均不触发**；M 臂存在地图稀疏混杂，不写"记忆有害"，记忆仍只作机制。
> v8 数据作废（用履带 odom 判定，实测偏差达 16 m）；系统改动见变更记录。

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

## 10. v9 最终版（真履带 + 真值位姿/真值判定，2026-12-13）

**评估方式修正**：v8 的 SR 用履带 `/odom` 判定；真实履带牵引生效后 `/odom` 由履带速度积分、会持续"前进"，
实测真值偏差可达 **16 m** → **v8 数据作废**。按 HOSTCOMPUTER 设置改为：
`steering_efficiency=1.0`；新增 `OdometryPublisher → /odom_true`（世界真值）；
规划位姿用 spawn 系真值 `/odom_rel`（`odom_relay.py`，隔离定位误差）；TF 同步；**成功率按真值 ≤0.5 m 判定**。

| 世界 | 臂 | n | SR | 平均终点距离（真值） | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | **40%** | 4.62 m | 0.129 |
| maze | M | 10 | 0% | 7.99 m | 0.264 |
| rubicon | S | 10 | **40%** | 6.11 m | 0.348 |
| rubicon | M | 10 | 0% | 8.98 m | 0.043 |

> 口径注：表中「平均终点距离」为 v9 统计的 `meanD`（每回合真值优先、缺真值时用节点自算距离）。若只用 `final_dist` 列全样本求均值，则为 4.60 / 7.98 / 6.10 / 8.98 m（差异 ≤0.02 m，不影响 SR 与配对差）。

- **40/40 有效**（v9 首轮 16 格因双实例资源竞争丢帧，已顺序重跑补齐）；pooled：**S 40% / M 0%**，SR 差 **40.0 pp**。
- **规则判定**：R1 要求"SR 差<25 pp 且抖动差<2×"——SR 差 40 pp（不满足）→ **R1 未触发**；
  R14 灰区只覆盖 20–30 pp——40 pp **也不落灰区** → **R1/R14 均不触发**。
- 但 M 臂 0/10 伴已知混杂（v9 CSV 实测 `cells_median`）：maze M 中位 4.5（2–34，其中 3 次 27–34）vs maze S 中位 16.5（4–20）；rubicon M 中位 2.5（0–6）vs S 中位 16.5（0–36）；M 地图点数均值 8.6–9.9 k vs S 19.6–21.0 k；单帧耗时更高。
  → 按诚实性原则：**不把"S 优于 M"归因为记忆有害**；记忆仍只作第 6 章机制、不主张独立贡献。
- 结论：D1 可用于第 7 章"机制与边界"描述；**记忆（C2）不获独立增益证据**，与 MTG-6 的 C1 主贡献定位一致。

## 11. 未闭环

- Rubicon 世界本身仍未修复（需 DART 6.13 + 重编 gz-physics5，或换真机/换仿真平台）。
- M 臂地图总体偏稀（v9 `cells_median` 中位：maze M 4.5、rubicon M 2.5；S 均 16.5），若 T-24 主实验要用记忆臂，需先修地图密度。
