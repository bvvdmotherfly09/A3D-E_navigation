# UGV 履带车 A3D / A3D-E 导航 —— 交接手册

> 仓库：`ugv_tracked_sim`（工作区根目录）
> 分支：`HOSTCOMPUTER`（原 `feat/enu-b2`；2026-12-09 V3 已归档）
> 最后更新：2026-12-09
> 运行环境：Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty (gz-sim 10.5) / Python 3.14

---

## 0. 一句话结论（TL;DR）

- **已打通**：FAST-LIO2（M1，15 m 3D）→ M2（15 m 2.5D 地面）→ A3D / A3D-E；ENU 桥、GNSS 1 Hz 低频纠偏、ZUPT、盲逃逸、健康门控、LIO 复位看护、1 m 到达判据都已实现。
- **已打通（仿真验收）**：2026-12-06 用 **任务级 waypoint + M1/M2/A3D-E** 在 concave seed1 干净到达：`terminal_ARRIVED`，284 s，A3D 距目标 3.81 m，真值距目标 **4.70 m**，A3D−真值 1.19 m。waypoint 路线取自 V1.5 的 3/3 成功轨迹（北侧绕脊）。
- **根因/边界**：南坡 25–45°、少垂直结构，FAST-LIO 的 x/y 可观性差；LIO 平滑漂移（~1.5 m/s）→ M2 被污染 → A3D-E 在脊脚选点/绕行失败。不是单点 bug。**任务级 waypoint 绕开了这个局部陷阱；现场 2 km 仍建议 P2。**
- **下一步推荐**：现场 2 km/5 m 走 **P2**——LIO 退化时切 V1.5 的 `/odom` + IMU + 2.5D 局部图；**点云源用 M1 重新生成 M2_fb**，不要直接复用已含退化 LIO 变换的 M2（详见 §10）。仿真验收已由 waypoint harness 先通过。
- **当前测试判据**：A3D 到达 **4.0 m**（用户允许 5 m；4.0 更严，保证真值 <5 m）；GNSS 浮动误差 5 m 时真值误差约 1–2 m。

### 0.1 2026-12-07 同条件对比（新增）

- **统一改造**：A3D/A3D-E 只保留一份代码/一套参数；`source` 切换
  `localmap_v15`（V1.5 `/odom`+IMU+LocalMap）与 `fastlio_m2`（FAST-LIO2+M1→M2+ENU）。
  两套统一 **GNSS 1 m、`goal_tolerance=1 m`、16 Hz、scan off、router off、P1 off**。
- **结果**（详见 [docs/COMPARE_RESULTS.md](docs/COMPARE_RESULTS.md)）：
  concave 3 seeds，S15 **2/3 规划到达**（1/3 严格真值 ≤1 m；s1 真值 1.013 m），
  S2 **0/3**（10.4–13.9 m 停住/ABORT）。平地/坡面 S15 7/7、S2 5/7。
  trap 两套都未到达。
- **结论**：同一 A3D-E 下，差异来自 localmap/odometry；当前 V2 的短板仍是
  FAST-LIO 脊脚退化 + M2，不是逃逸层。P2 仍是下一步。
- **代码**：`source_v15.py`、`local_map_v15.py`、`a3d_compare.launch.py`、
  `runs/compare/run_compare.sh`、`runs/compare/analyze.py`；`colcon test` 106/106。
- **注意**：1 m 到达 + 1 m GNSS 很紧，报告必须分开 `planner_arrived` 与
  `truth_arrived`；V1.5 不消费 GNSS，S2 消费，不能把差异全归因于 localmap。

### 0.2 2026-12-09 V3 交付（覆盖本节 V2 主线的下一步）

- **V3 = V1.5 主线 + P0 航向 + 低频 GNSS ENU，不引入 LIO**。它继承 V1.5 的
  `/odom` + IMU + 0.15 m 2.5D `LocalMap`，只加 P0 零偏补偿和 `[E,N,ψ]` ENU EKF。
  V2 是并行的 FAST-LIO2/M1/M2 尝试，**不是 V3 的父版本**；V3 不启动
  `fast_lio`、`surface_builder`、`enu_bridge`。
- **交付**：tag `v3.1-deploy-ready`；`src/a3de_deploy` 已由 V2 替换为 V3
  （`a3de_odom` + `a3d_e_node` + `lower_bridge`），preflight/bench 同步重写；
  `colcon test` 122/122。
- **仿真**：规划 12/13、严格真值 9/13；失败集中在 slalom 末端 1.14–1.24 m
  与 concave seed1 STALLED。1 m GNSS 绝对误差是主因；2 km 现场未验收。
- **本文第 1/8/10 节的 V2/LIO/M2/P2 内容保留为历史**；V3 的架构、参数、
  测试矩阵与上车步骤见 [docs/V3_GNSS_LOCALIZATION.md](docs/V3_GNSS_LOCALIZATION.md)
  与 [src/a3de_deploy/README.md](src/a3de_deploy/README.md)。
- **版本树**见 [ARCHITECTURE.md](ARCHITECTURE.md)：V1.0–V1.5 主线，V2 并行，
  V3 继承 V1.5。

---

## 1. 系统架构与数据流

```text
                     Gazebo (a3d_concave.sdf)
                              │
              ┌───────────────┼────────────────┐
              │ /scan (Livox) │ /imu          │ /odom (履带里程计)
              ▼               ▼                ▼
        FAST-LIO2 (lio_sim.yaml)          lower_emulator / lower_bridge
        /lio/local_map  (M1, map, 15 m 3D)      │
              │                                 │ /cmd_vel
              ▼                                 ▼
        surface_builder  ── M1 → M2 ──► /a3d/local_surface (enu, 2.5D)
              │  (surface_map.py)                 │
              │ /a3d/surface_status                ▼
              │                            A3D / A3D-E node
              │                            /a3d/status, /a3d/motion_setpoint
              │                                 │
              ▼                                 ▼
        enu_bridge (ENU EKF [E,N,psi])     lower_bridge → 履带
        /gnss/fix (10 Hz) → 1 Hz median update
        /odom_enu, /enu/local_map, /gnss/align
        TF enu→map→lio_body→base_link
              │
              ▼
        lio_supervisor (P1, 当前测试关闭)
        /lio/reset → 重启 FAST-LIO + A3D-E
```

### 1.1 M1 / M2 的定义

| 名称 | 内容 | 坐标系 | 生产者 | 消费者 |
| --- | --- | --- | --- | --- |
| **M1** | FAST-LIO 15 m 3D 局部点云，含墙/台阶/地面 | `map` | `fast_lio` → `/lio/local_map` | `surface_builder`、调试 |
| **M2** | 从 M1 生成的 15 m **2.5D 地面**；min-z、去尖刺、2×3×3 中值、连通域、去墙/台阶（台阶保留为高度跳变） | `enu` | `surface_builder` → `/a3d/local_surface` | A3D / A3D-E |
| **M2_fb** | P2 退化模式：**用 M1 + V1.5 位姿**重新生成的 2.5D | `enu` | 待实现（§10） | A3D / A3D-E |

> **关键原则**：A3D 只吃 2.5D；M1 是点云源；正常 M2 用 LIO 变换，退化 M2_fb 用 V1.5 变换。不要把 M1 原始 3D 直接喂 A3D，也不要把已含退化 LIO 变换的 M2 直接复用。

### 1.2 七模块 / A3D-E

- A3D：SS-Map（N=24，宽 0.57 m）+ DBSCAN + SVD 坡度 + TFSI/TFSH/TFSF + sigmoid λ + 力 `F_R/θ_R/v_R`。
- A3D-E：D1–D4 检测、SA/greedy/random 选点、虚拟点、侧向 waypoint 链、L1/L2/restart、`rear_point`、盲逃逸。
- 到达判据：`goal_tolerance`（A3D 与 A3D-E 共用）当前 **4.0 m**（用户允许 5 m）。

---

## 2. 目录 / 文件地图

### 2.1 核心代码

| 文件 | 作用 |
| --- | --- |
| `src/a3d_nav/a3d_nav/surface_map.py` | 纯 NumPy 的 M1→M2（`SurfaceParams`/`SurfaceResult`/`build_surface`） |
| `src/a3d_nav/a3d_nav/surface_builder.py` | ROS 节点：`/lio/local_map` → `/a3d/local_surface`；健康冻结；`/lio/reset` 清图；keyframe dump |
| `src/a3d_nav/a3d_nav/enu_kf.py` | 3 状态 ENU EKF `[E,N,psi]`；`zupt_increment`；`reanchor`；`transform_map_pose` |
| `src/a3d_nav/a3d_nav/enu_node.py` | ENU 桥：1 Hz GNSS 中值更新、卡方门控、重锚、ZUPT、LIO 速度门控、`/lio/reset` |
| `src/a3d_nav/a3d_nav/gnss_align.py` | `wrap_angle`、`GnssAligner` 等 |
| `src/a3d_nav/a3d_nav/a3d_core.py` | A3D 七模块核心 |
| `src/a3d_nav/a3d_nav/a3d_node.py` | A3D 节点；`goal_tolerance`；预测器；CSV |
| `src/a3d_nav/a3d_nav/a3d_e_core.py` | A3D-E 状态机（NAVIGATE/ESCAPE/ABORT/ARRIVED）、选点、链、盲逃逸、close-goal |
| `src/a3d_nav/a3d_nav/a3d_e_node.py` | A3D-E 节点；虚拟点采样（rear / goal-side）、参数、CSV |
| `src/a3d_nav/a3d_nav/lio_supervisor.py` | P1 看护：DEGRADED+speed_reject → `/lio/reset` + 重启 LIO/A3D |
| `src/a3d_nav/a3d_nav/surface.py` | `SurfaceView`（栅格、高度/坡度查询） |
| `src/a3d_nav/a3d_nav/pose_predictor.py` | 位姿预测；`max_correction=0`（硬锚定） |
| `src/a3d_nav/a3d_nav/lower_bridge.py` | 串口/仿真下位机桥；看门狗 |
| `src/fast_lio/src/laserMapping.cpp` | FAST-LIO2 主程序；`No Effective Points!` 在 L836–877 |
| `src/ugv_description/urdf/ugv.urdf.xacro` | 车体、传感器、GNSS 噪声、履带参数 |

### 2.2 配置

| 文件 | 关键内容 |
| --- | --- |
| `src/fast_lio/config/lio_sim.yaml` | `blind=0.4`、`max_range=15`、`filter_size_surf/map=0.2`、`point_filter_num=2`、`acc_cov=1e-3`、`gyr_cov=1e-6`、`b_acc_cov=1e-9`、`b_gyr_cov=1e-12`、`prune_tree_enable=false`、`max_iteration=4` |
| `src/a3d_nav/config/surface_params.yaml` | M2：`resolution=0.20`、`radius=15`、`despike_threshold=0.20`、`despike_std=0.12`、`smooth_passes=2`、`min_component_cells=15`、`wall_extent=0.50` |
| `src/a3d_nav/config/a3d_params.yaml` | `goal_tolerance: 4.0`、`predict_max_correction: 0.0` 等 |
| `src/a3d_nav/config/a3d_e_params.yaml` | `phase_stop_deg: 20`、`chain_max_points: 10`、`vp_dist_max: 8`、`w_rear: 2.5`、`close_goal_dist=15`、`close_goal_w_rear=1.0`、`goal_side_*`、`escape_min_v_ratio=0.25` |

### 2.3 启动 / 运行

| 文件 | 作用 |
| --- | --- |
| `src/a3d_nav/launch/a3d_e_demo.launch.py` | 主 launch：Gazebo + FAST-LIO + ENU + surface + A3D-E + lower |
| `src/a3d_nav/launch/a3d_demo.launch.py` | 基线 A3D（非 E） |
| `runs/run_one.sh` | 单次场景测试编排（启动、真值、看门狗、停止、meta） |
| `runs/truth_log.py` | 记录 Gazebo 真值 / LIO / A3D 位姿到 `truth.csv` |
| `runs/laststate.py` | 读 `run.csv` 的终端状态/路径 |
| `runs/plot_keyframe.py` | 关键帧 3D 环境 / A3D / M1M2 图 |
| `runs/kill_stack.sh` | 按 domain/partition 清理；**注意命令行自匹配**（§11） |
| `runs/compare_v1v2/` | V1.5 vs V2 对比数据 |

### 2.4 文档 / 图

- `docs/M2_LOCAL_SURFACE.md`：M2 设计、离线/在线结果、ZUPT、盲逃逸、keyframe、南坡 LIO 分析。
- `docs/ENU_B2.md`：ENU 桥设计、1 Hz GNSS、门控/重锚、参数表。
- `docs/V2_CONCAVE_FAILURE.md`：V2.1 失败分析。
- `docs/keyframe_*.png`、`docs/south_*.png`：关键帧可视化。

### 2.5 测试

```bash
cd src/a3d_nav
PYTHONPATH=. python3 -m pytest -q test/          # 或 colcon test
```

当前：**107 tests, 0 failures**（`test_surface_map.py` 8、`test_a3d_e_core.py` 18、`test_enu_kf.py` 14 等）。

---

## 3. 环境、构建、测试

### 3.1 环境

```bash
# ROS 2 Lyrical
source /opt/ros/lyrical/setup.bash
# 注意：在 set -u 下 source install/setup.bash 会因 COLCON_TRACE 未定义失败
set +u
source install/setup.bash
set -u
```

- Gazebo：`gz sim` / `ros_gz_sim`；世界 `a3d_concave.sdf`。
- Python 3.14、NumPy、matplotlib。
- 资源：8 核 / 4.3 GB；**同时只能跑一个 V2 实例**。

### 3.2 构建

```bash
cd /home/rosetta/文档/deepseek-harness/default-workspace/ugv_tracked_sim
set +u
source /opt/ros/lyrical/setup.bash
colcon build --packages-select a3d_nav --symlink-install
source install/setup.bash
```

改了 URDF / launch / yaml 时，建议同时构建 `ugv_description`：

```bash
colcon build --packages-select a3d_nav ugv_description --symlink-install
```

> `install/` 里的 launch/yaml/URDF 是**拷贝**（不是全 symlink）；改完必须重新 build，否则测试仍用旧值。

### 3.3 测试

```bash
set +u; source /opt/ros/lyrical/setup.bash; source install/setup.bash; set -u
colcon test --packages-select a3d_nav
colcon test-result --verbose
```

---

## 4. 运行一次 concave 测试

### 4.1 标准命令

```bash
cd /home/rosetta/文档/deepseek-harness/default-workspace/ugv_tracked_sim
OUT=$PWD/runs/<组>/concave/<tag>
mkdir -p "$OUT"
OUT_BASE=$PWD/runs/<组> \
TRUTH_LOG="$OUT/truth.csv" \
INSTANCE=2 \
./runs/run_one.sh concave a3de 600 <tag> 1 auto 26 0
```

参数：`<map> <arm> <wall_s> <tag> <seed> <spawn_z> <goal_x> <goal_y>`。

- `map=concave`，`arm=a3de`，`wall=600`，`seed=1`，`spawn_z=auto`，`goal=(26,0)`。
- `INSTANCE=2` 使用 `ROS_DOMAIN_ID=12 / GZ_PARTITION=a3de_2 / HOME=$PWD/.run_home_2`。
- 关闭 P1 复位：`LIO_RESET_ENABLE=false`。
- 改相位退出角：`PHASE_STOP=20`。

### 4.2 输出

| 文件 | 内容 |
| --- | --- |
| `console.log` | 全量 launch 日志（A3D、ENU、surface、fast_lio、supervisor） |
| `truth.csv` | `stamp,src,x,y,z,yaw`；`src=true/lio/...` |
| `run.csv` | A3D 每帧：`t,x,y,yaw,dist,theta,v_ratio,v,state,i_goal,z,map_points,h0..h23` |
| `enu.csv` | `t,E,N,yaw_enu,psi,tx,ty,gnss_e,gnss_n,gnss_sigma,d2,accepted,reject_streak,health,lio_x,lio_y,lio_yaw` |
| `escape.csv` | A3D-E：`t,mode,reason,virtual,real_goal,dist,v_ratio,theta_deg,...` |
| `meta.txt` | `stop_reason`、`wall_elapsed_s`、`path_so_far_m` 等 |
| `debug/` | `snapshot_*.pkl`（A3D 现场） |

### 4.3 判读

- `stop_reason=terminal_ARRIVED`：A3D 到达（4 m，规划系）。
- `terminal_LOW_FORCE` / `terminal_ABORT`：卡死/逃逸重启耗尽。
- `wall_timeout`：600 s 预算用完。
- 真值误差：用 `truth.csv` 的 `src=true` 与 `run.csv` 最后一行计算；5 m GNSS 下 **1–4 m 属正常**。

### 4.4 停止 / 清理

```bash
# 优先用脚本（domain/partition 对）
ROS_DOMAIN_ID=12 GZ_PARTITION=a3de_2 HOME=$PWD/.run_home_2 ./runs/kill_stack.sh
```

**不要**在调用 `kill_stack.sh` 的同一 shell 命令行里出现 `install/a3d_nav/lib`，脚本的进程扫描会把调用 shell 也杀掉（见 §11）。

---

## 5. 关键参数速查

### 5.1 ENU / GNSS

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `gnss_update_hz` | 1.0 | 低频 GNSS 更新 |
| `gnss_sigma` | **5.0** | 5 m 浮动误差；无 covariance 时的 fallback |
| `gnss_window` / `gnss_min_fixes` | 10 / 5 | 最近 1 s 中值；等效 σ≈1.6 m |
| `gnss_gate_chi2` | 9.21 | 2D 99% |
| `reanchor_time` / `reanchor_dist` | 10 s / 2 m | 持续拒绝后的重锚 |
| `degraded_reanchor_time` / `_rejects` | 2 s / 3 | 退化快速重锚 |
| `max_lio_speed` | **0.6 m/s** | 物理速度门控（车 v_max=0.28）；超过则丢平移、保 yaw |
| `zupt_enable` / `zupt_v_eps` / `zupt_w_eps` | True / 0.03 / 0.10 | 原地转/静止防漂 |
| `update_psi` | False | GNSS 位置不更新航向 |

### 5.2 M2

| 参数 | 值 |
| --- | --- |
| `resolution` | 0.20 m |
| `radius` | 15.0 m |
| `despike_threshold` / `despike_std` | 0.20 / 0.12 |
| `smooth_passes` | 2 |
| `min_component_cells` | 15 |
| `keep_disconnected_components` | True |
| `wall_extent` | 0.50 |
| `freeze_on_degraded` / `freeze_hold` | True / 5.0 s |

### 5.3 A3D-E

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `goal_tolerance` | **4.0** | A3D + A3D-E 共用（用户允许 5 m；4.0 用于保证真值 <5 m） |
| `phase_stop_deg` | 20.0 | 相位链退出阈值 |
| `chain_max_points` | 10 | 链最大点数 |
| `vp_dist_max` | 8.0 | 虚拟点最大距离 |
| `w_rear` | 2.5 | 后向偏置（远离目标 <15 m 时用 1.0） |
| `close_goal_dist` / `close_goal_w_rear` | 15.0 / 1.0 | 近距离降后向偏置 |
| `close_goal_exit_dist` | 12.0 | 目标扇区自由时提前退出 ESCAPE |
| `goal_side_*` | 35–100°、4–12 m、dz ∈ [−0.8,0.6] | P0.5 目标侧绕行点 |
| `escape_min_v_ratio` | 0.25 | 盲逃逸速度下限 |

### 5.4 FAST-LIO

`src/fast_lio/config/lio_sim.yaml`：`blind=0.4`、`max_range=15`、`filter_size_surf/map=0.2`、`point_filter_num=2`、`acc_cov=1e-3`、`gyr_cov=1e-6`、`b_acc_cov=1e-9`、`b_gyr_cov=1e-12`、`prune_tree_enable=false`、`max_iteration=4`。

---

## 6. 基线与测试结果

| 方案 | 场景 / 条件 | 结果 | 真值 / 备注 |
| --- | --- | --- | --- |
| **V1.5** | concave seed1–3，1.2 m GNSS | **3/3 ARRIVED** | 0.372 / 0.389 / 0.432 m |
| **V2.1** | concave | STALLED | 14.404 m |
| **V2.1** | concave | wall timeout | 15.390 m |
| **M2 + A3D-E** | `a3de_m2s1e` | 未到达，手动停 | 210× `No Effective Points`、53× jump rejected、2× reanchor；A3D−真值 1.58 m |
| **M2 + 健康门控** | `a3de_health`，1.2 m GNSS | wall_timeout 621 s | 真值 (20.30,−7.76)，A3D−真值 2.01 m，距目标 9.63 m；116× speed gate、30× freeze |
| **P1 复位** | `a3de_p1b` | 4× RESET 耗尽 | 真值 (23.6,−27.7)，距目标 27.9 m；A3D−真值 0.13 m；M2 343 点 |
| **5 m GNSS 短测** | `a3de_g5b`，120 s | wall_timeout | 原始 GNSS 单帧 ~9.2 m；EKF/A3D−真值 ~3.9 m；中值窗生效 |
| **1 m 到达 + P1** | `a3de_tol1b` | 4× RESET 耗尽 | 真值 (−18.6,−14.1)，距目标 48 m；A3D−真值 1.74 m |
| **P0（关 P1 + close-goal）** | `a3de_p0` | ABORT 4× restart，220 s | 真值 (13.88,−0.85)，距目标 13.35 m；A3D−真值 1.20 m |
| **P0.5（目标侧绕行）** | `a3de_p05` | ABORT 4× restart，307 s | 真值 (15.65,2.42) z≈4.83（爬上脊），距目标 10.34 m；A3D−真值 0.57 m |
| **任务 waypoint + M1/M2/A3D-E** | `a3de_router4`，5 m GNSS，P1 off | **terminal_ARRIVED，284 s** | A3D (24.49,3.49)，距目标 3.81 m；真值 (24.95,4.58)，**距目标 4.70 m**；A3D−真值 1.19 m；路径 77.6 m |

> 结论：**位姿层已经能用**（5 m GNSS 下 A3D−真值 0.5–2 m；健康门控把 26 m 跳变压到 2 m 内），**卡在“局部图 + 绕脊路线”**。

---

## 7. 本次会话已实现的改动（全部未提交）

### 7.1 M2 局部地面

- 新增 `surface_map.py`：纯 NumPy，0.2 m、15 m、min-z、despike、2× 中值、行游程连通域、`min_component_cells=15`；墙/台阶删除，台阶保留高度跳变。
- 新增 `surface_builder.py` + `scripts/surface_builder`：M1→M2，发布 `/a3d/local_surface` / `/a3d/surface_status`；健康冻结；`/lio/reset` 清图。
- 性能：初版 456–830 ms → 行游程 + 排序中值 **35–128 ms**。

### 7.2 A3D-E

- 盲逃逸：`field_blind`、`escape_min_v_ratio=0.25`、`_blind_aim`（144 格全堵时不 hold）。
- close-goal：`close_goal_dist/w_rear/exit_dist`；近距离降后向偏置、目标扇区自由时提前退出。
- P0.5 目标侧采样：`goal_side_point/dist/angle_lo/hi/dist_min/max/dz`；按“该侧最佳候选”选边。
- `goal_tolerance` 统一到 **4.0**（A3D 与 A3D-E 共用；仿真验收允许 5 m，取 4.0 更严）。
- **任务级 `goal_router`**：按 V1.5 成功轨迹发 waypoint；每次换点通过 `a3d_e_node.on_goal` 清掉 ESCAPE/虚拟点，避免旧状态残留。
- CSV 跨复位 append（`a3d_node` / `a3d_e_node`），避免 runner 的 `path_so_far` 归零误判。

### 7.3 ENU / GNSS

- ZUPT：`zupt_increment`，用 `/a3d/motion_setpoint` 的 cmd 判断原地转/静止。
- 速度门控：`max_lio_speed=0.6`；超过则丢平移、保 yaw。
- 退化快速重锚：`degraded_reanchor_time=2 s` / `degraded_reanchor_rejects=3`。
- GNSS **5 m**：URDF 水平噪声 `4.5e-5°`（≈5 m）；launch `gnss_sigma=5.0`；10 帧中值窗（等效 σ≈1.6 m）；初始化也等 5 帧。
- `/lio/reset`：`enu_bridge` 保留 ENU 位置、旋转 `psi` 保持航向连续、清 `last_lio`；`surface_builder` 清 M1/M2。

### 7.4 P1 看护

- `lio_supervisor`：`DEGRADED+speed_reject` 持续 2 s → `/lio/reset` + 重启 LIO/A3D；`cooldown=20 s`，`max_resets=4`。
- launch `respawn=True`（fast_lio / a3d）；`lio_reset_enable` 可关。
- **注意**：P1 在脊脚会清掉 A3D-E 的 ESCAPE/虚拟点，路线被打散；当前测试建议 `LIO_RESET_ENABLE=false`。

### 7.5 工具

- `run_one.sh`：可选 `surface_dump_dir`/`force_vp` 只在非空时传；`LIO_RESET_ENABLE`、`PHASE_STOP`。
- `plot_keyframe.py`：3D 环境 / A3D / M1M2 关键帧。
- `docs/M2_LOCAL_SURFACE.md`、`docs/ENU_B2.md`、`docs/V2_CONCAVE_FAILURE.md`。

---

## 8. 失败根因（按重要性）

1. **南坡 FAST-LIO 退化**：25–45° 光滑坡、少垂直结构，x/y 不可观；平滑漂移 1.2–1.5 m/s，偶尔 `No Effective Points!`。M1 的**全局**位姿不可信；局部几何相对可用。
2. **M2 被污染**：M2 用 `T_enu_map` 变换；LIO 漂移时 M2 的 ENU 几何跟着漂；A3D-E 在脊脚看到的是错位的图。
3. **A3D-E 绕脊策略不足**：后向虚拟点把车带向西；P0 的 close-goal 只在允许扇区里改排序，目标扇区被脊挡住时无效；P0.5 的目标侧采样会选到“局部平的脊顶”，车爬上脊后 VP-stall/ABORT。
4. **P1 复位时机不对**：在可恢复的坡面反复复位，清空 ESCAPE 状态，反而把路线打散（4 次后预算耗尽）。
5. **5 m GNSS 的物理极限**：1 Hz 中值窗把全局误差压到 ~1–4 m；**1 m 真值到达不可保证**。

---

## 9. 当前未决问题

- concave 的**通用局部算法**仍会在 (13–16, −1..3) 脊脚 ABORT；仿真验收通过的是**任务级 waypoint**，不是 A3D-E 自己找到了绕脊路线。
- 5 m GNSS 下“到达”的定义：A3D 规划系 4.0 m vs 真值 5 m 不等价；当前验收口径为 A3D 4.0 m 且真值 <5 m。
- P1 是否保留：作为“LIO 彻底死掉”的安全网可以，但不应在“坡度退化”时触发。
- 生成物（`docs/*.png`、`runs/*`）是否入库；当前未提交。

---

## 10. 下一步：P2 设计（推荐）

### 10.1 结论

**点云源用 M1，不用 M2。** 退化时用 M1 + V1.5 位姿重新生成 `M2_fb`，A3D 仍只吃 2.5D。

| 模式 | 点云源 | 变换 | A3D 输入 |
| --- | --- | --- | --- |
| 正常 | M1 | LIO `T_enu_map` | M2 |
| P2 退化 | **M1** | V1.5 `T_enu_base`（odom+IMU，ENU 对齐） | **M2_fb** |
| 不要 | M2 | 已含退化 LIO 变换 | — |

### 10.2 变换

```text
T_fb = T_enu_base_v15 · inv(T_map_base)
p_enu = T_fb · p_map
```

- `T_map_base`：LIO 的 `map<-base_link`；
- `T_enu_base_v15`：V1.5 的 `enu<-base_link`；
- M1 局部几何保留，全局放置由 V1.5 提供。

等价：M1 先转机器人局部坐标建 2.5D，再用 V1.5 位姿放回 ENU。

### 10.3 切换

- 正常：A3D 位姿 = `TF enu<-base`（LIO），图 = M2；
- 退化：A3D 位姿 = V1.5 `/odom_enu`，图 = M2_fb；
- **位姿 + 地图原子切换**；切换时清 A3D-E ESCAPE/虚拟点；
- 恢复健康后切回 M2 + LIO 位姿；
- `surface_builder` 加 `fallback` 分支/`T_fb`；可复用 `build_surface`，也可切 V1.5 的 0.15 m/replace。

### 10.4 其他候选

- **任务 waypoint harness（已用于仿真验收）**：用 V1.5 成功轨迹发 9 个 waypoint；A3D-E 仍消费 M1/M2。**这是仿真任务层，不是现场通用规划器。**
- **P0.5b**：目标侧采样用 **ESCAPE 起始 z** 做绝对高度门控（不是当前 z），加 M2 射线/路径可行性；没有低绕行点就回退安全探索/保持。
- **全局低路线**：用 15 m M2/高度图先选低处绕脊路线，再交给 A3D-E。
- **P3**：FAST-LIO 侧（密度/距离/特征/零偏/退化约束）；短期难保证 600 s。

---

## 11. 常见坑 / 排障

### 11.1 `pkill -f` 自匹配（最危险）

- `lio_supervisor` 的命令行包含参数值 `a3d_e_node` / `fastlio_mapping`，裸 `pkill -f` 会**杀掉 supervisor 自己**（曾出现 36 次 RESET 循环）。
- 已修为：`pgrep -f` 取 PID，过滤 `os.getpid()` 与 `os.getppid()`，再 `os.kill`。
- **测试编排**同样：不要在 runner 的命令行里出现 `a3d_e_node`/`fastlio_mapping` 字符串（例如 `pgrep ... a3d_e_node`），否则会被 supervisor 的 pkill 误杀。
- 清理进程推荐用 `/tmp/cleanup_sim.py`（脚本文件，命令行不含关键字）：扫描 `/proc`，按关键字杀，排除自身/父进程。

### 11.2 `kill_stack.sh` 杀调用 shell

- 脚本按命令行关键字 `install/a3d_nav/lib` 扫描；如果调用 shell 的命令行里也包含该字符串，会把调用 shell 杀掉。
- 解决：用脚本路径调用，或先 `job_kill`，再用 PID 清理。

### 11.3 空 launch 参数

- `surface_dump_dir:=`、`force_vp:=` 为空时 launch 报 `malformed launch argument`。
- `run_one.sh` 已改为**仅非空时**追加。

### 11.4 `set -u` + `source install/setup.bash`

- `COLCON_TRACE` 未定义会失败；用 `set +u` 包住。

### 11.5 CSV 截断

- A3D 复位会重开 CSV；已改为 append（首次写 header），否则 runner 的 `path_so_far` 归零会误判 `no_motion`。

### 11.6 其他

- 同时只能跑一个 V2 实例（RAM 4.3 GB）。
- `install/` 的 launch/yaml/URDF 是拷贝；改完必须 build。
- `force_side`/`force_vp_x/y`/`force_vp` 仅复现用，默认 0/空。
- `predict_max_correction=0`（硬锚定）；改回 0.1 会在脊顶滞后 5 m。
- `map_timeout=0.8`；M2 停发会让 A3D 停。

---

## 12. Git / 交接清单

### 12.1 当前状态

```text
分支：HOSTCOMPUTER（原 feat/enu-b2）
状态：V3 已提交并 push；tag v3.1-deploy-ready
remote：ssh://git@ssh.github.com:443/bvvdmotherfly09/A3D-E_navigation.git
SSH：.a3d_ssh/id_ed25519；.a3d_ssh/known_hosts；需要 GIT_SSH_COMMAND
V1.5 基线：tag v1.5（原 ../ugv_v1 worktree 已清理；恢复：`git worktree add ../ugv_v1 v1.5`）
分支模型：HOSTCOMPUTER / SLAVECOMPUTER / INTEGRATION，见 ARCHITECTURE.md
```

### 12.2 提交前检查

```bash
git status -s
colcon test --packages-select a3d_nav
colcon test-result --verbose
# 只提交源码/配置/文档；runs/ 与 docs/*.png 按需
```

### 12.3 建议提交拆分

1. `feat(enu): 1 Hz GNSS median + 5 m sigma + speed gate + ZUPT`
2. `feat(surface): M1→M2 2.5D surface builder + health freeze`
3. `feat(a3d-e): blind escape + close-goal + goal-side bypass + 4 m arrival`
4. `feat(lio): reset supervisor + /lio/reset + respawn`
5. `feat(mission): goal_router waypoints + on_goal reset`（仿真任务层）
6. `docs: M2/ENU/handover`
6. （P2 完成后）`feat(fallback): M2_fb from M1 + V1.5 pose`

### 12.4 接手第一件事

1. 读本手册 §0/§8/§10。
2. 先重新 build（旧 build/install 已清理），再跑一次短测（120 s）确认 `gnss_sigma=5.0`、`goal_tolerance=4.0`、M2 正常。
3. 决定验收口径（A3D 4 m vs 真值 5 m）。
4. 仿真验收：跑 `a3de_router4` 这组（waypoint + 4.0 m + 5 m GNSS + P1 off）复现 4.70 m。
5. 现场：优先做 **P2**：M1 + V1.5 位姿的 `M2_fb`，原子切换位姿/地图；再跑 2 km。
6. 如果 P2 仍不过，再考虑 P0.5b 的绝对高度门控/路径可行性，或全局低路线。

---

## 13. 关键命令备忘

```bash
# 构建
set +u; source /opt/ros/lyrical/setup.bash
colcon build --packages-select a3d_nav ugv_description --symlink-install
source install/setup.bash

# 单测
colcon test --packages-select a3d_nav && colcon test-result --verbose

# 600 s concave（P1 关，P0.5 参数）
OUT=$PWD/runs/test/concave/a3de_x
mkdir -p "$OUT"
OUT_BASE=$PWD/runs/test TRUTH_LOG="$OUT/truth.csv" INSTANCE=2 \
LIO_RESET_ENABLE=false PHASE_STOP=20 \
./runs/run_one.sh concave a3de 600 x 1 auto 26 0

# 真值误差
python3 - <<'PY'
import csv, math
run = list(csv.DictReader(open('$OUT/run.csv')))[-1]
tr = [r for r in csv.DictReader(open('$OUT/truth.csv')) if r['src']=='true'][-1]
print('A3D-truth', math.hypot(float(run['x'])-float(tr['x']), float(run['y'])-float(tr['y'])))
PY

# 清理
python3 /tmp/cleanup_sim.py     # 或 kill_stack.sh（注意 §11.2）
```

---

## 14. 联系人 / 资产

- 代码/数据：本工作区 `ugv_tracked_sim`；V1.5 基线 tag `v1.5`（worktree 已清理，按 §12.1 恢复）。
- 关键数据（清理后仅保留成功 run）：
  - **最新成功**：`runs/test_router/concave/a3de_router4`（waypoint + M1/M2/A3D-E，284 s，真值距目标 4.70 m）。
  - 旧 `compare_v1v2/`、`m2_test/`、`keyframe/`、失败 `test_*` 已清理；V1.5 数据可用 tag `v1.5` 重新跑。
- 远程：`origin` 保留 `HOSTCOMPUTER`、`SLAVECOMPUTER`、`INTEGRATION` 三条长期分支；`main` 暂时作为 GitHub 默认分支保留（切默认到 `INTEGRATION` 后删除）；`Host_Computer*`、`feat/enu-b2`、`Slave_Computer`、`integration*`、`test` 已合并/重命名并退休。旧 tip 仍可从新分支历史到达；版本树见 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

> **交接重点**：不要把“位姿稳了”当成“导航通了”。当前位姿层（ENU + 健康门控 + 5 m GNSS 中值）已经可用；真正缺的是 **退化时的局部图（M2_fb）和绕脊路线**。先做 P2，不要在 rear-bias / P1 复位上继续打转。
