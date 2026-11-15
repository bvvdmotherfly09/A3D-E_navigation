# A3D / A3D-E 算法与参数总览 **V1.2**

> 项目：基于 A3D 的地面机器人无先验地图非结构化地形自主导航方法
> 版本：**V1.2.0**（2026-11-15）｜仓库分支：`Host_Computer`
> 本文件把当前**算法结构、全部关键参数、仿真接口、实验结果与论文图**汇总到一处，
> 作为 V1.2 的版本说明；更细的推导见 `docs/A3D复现备忘录.md`、`docs/A3D_E.md`、
> 参数总表见 `docs/SIM_CONFIG.md`。

---

## 0. 一页结论

| 项 | 当前状态 |
| --- | --- |
| A3D 七模块 | SS-Map → DBSCAN → SVD 坡度 → TFSI/TFSH → TFSF → 转向因子 λ → 合力/速度；全链路 ROS 2 + Gazebo 闭环 |
| 感知/地图 | 15 m 2.5D SSLAM（0.15 m 栅格）+ 6 m A3D 场（24×5 cell）双层结构 |
| 稳定性 | 重力学绝对坡度，**仰 20° / 俯 12° / 滚转 ±10°**；flatness 门控 0.92 |
| 控制 | 20 Hz 规划（10 Hz 雷达 + 6 m 缓存），`V,<l>,<r>` 直控（下位机/仿真器 30 Hz） |
| A3D-E | D1–D4 死锁检测 + 侧面 waypoint 链（相位终止 30°）+ 切向取点 + 侧向选择 + 目标扇区自由退出 |
| concave 验证 | A3D：14.45 m FAILED；**A3D-E：2 个链点 / 56.8° / 57.5 m / 0.361 m ARRIVED** |
| 仿真真值 | `/odom_true`（Gazebo 模型世界位姿）；旧 `/odom` 为履带指令积分，不能作到达判据 |
| SSLAM 窗口 | **按里程计移动距离 10 m**（可选 ticks/time），静止不再清空地图 |

---

## 1. 系统结构

```
MID-360 点云 (10 Hz) ──► livox_clean ──► 15 m SSLAM (0.15 m 栅格, 距离窗口 10 m)
       │                                        │
IMU 200 Hz ──► 重力水平化                         ├─► 6 m 融合点云 (voxel 0.20 m)
       │                                        │
/odom_true (仿真真值) / 实车里程计 ──────────────► A3D 6 m 场
                                                 │
        SS-Map (N=24) → DBSCAN → SVD cell 坡度 → TFSI/TFSH → TFSF
                                                 │
                                 转向因子 λ (sigmoid) → F_R → v_R, θ_R
                                                 │
                              A3D-E hook（仅改写 i_goal / 虚拟扇区）
                                                 │
                              /a3d/motion_setpoint → lower_bridge (30 Hz)
                                                 │
                              V,l,r → lower_emulator（仿真）/ UART1（实车）
```

* **大范围 SSLAM**：15 m 半径、0.15 m 栅格、40 s→**10 m 距离窗口**、高度 ICP（`icp_mode=none` 固定 z 基准）；
* **小范围 path**：6 m 势场、24 条 0.57 m 宽走廊、每条 5 个 1 m cell，SVD 拟合 cell 平面；
* **A3D-E 只复用 `evaluate_planning()` hook**，不改 A3D 主链；基线 `a3d_demo` 与扩展 `a3d_e_demo` 参数/日志独立。

---

## 2. A3D 七模块与关键公式

| # | 模块 | 实现 |
| --- | --- | --- |
| 1 | SS-Map | 机器人中心 N=24 条矩形走廊（15°/条，宽 0.57 m=3×车宽），径向 1–6 m，5 个 cell |
| 2 | 遮挡过滤 | 每条走廊投影到 (lateral, radial)，DBSCAN（eps 0.35 m，min 3），前向间隙 >0.40 m 截断该簇及以远 |
| 3 | 坡度评估 | 每 cell 点集 SVD 拟合切平面，取方向性 pitch/roll（重力学绝对坡度） |
| 4 | TFSI/TFSH | 非对称稳定域：`TI=PI·RI`，`h_i` 为有效 cell 的 TI 均值 |
| 5 | TFSF | `h_i²·u_i`，`u_i` 为 cell 方向 |
| 6 | 转向因子 | sigmoid λ，目标扇区 2.00、每偏 1 扇区衰减 |
| 7 | 行驶参数 | `F_R=Σ λ_i h_i² u_i`，`θ_R=atan2(F_y,F_x)`，`v_R=‖F_R‖/Σλ_i` |

坡度门控：

* `pitch ∈ [−12°, +20°]`，`roll ∈ [−10°, +10°]`，否则 `TI=0`；
* `flatness=cos(pitch)·cos(roll) ≥ 0.92`（20°+10° 角点 0.925，保留整包络）；
* 任一路径上第一个 `TI=0` cell 起全部截断（更远 cell 不计入 h/flatness/吸引力）；
* 截断后至少 2 个有效 cell 才候选；候选之间取 `λ_i·h_i²·cos²(β_i−β_G)` 最大。

---

## 3. A3D 参数（`src/a3d_nav/config/a3d_params.yaml`）

> 顶层节点名使用通配 `/**`，**A3D 与 A3D-E 共用同一套 A3D 参数**（修复了 A3D-E 此前
> 因节点名 `a3d_e_node` 不匹配而退回代码默认 10/5/5、flatness 0.93 的问题）。

| 类别 | 参数 | 值 |
| --- | --- | --- |
| 车体 | `robot_width` / `robot_length` | 0.57 m / 0.28 m |
| SS-Map | `n_sectors` / `r_min` / `r_max` / `cell_size` | 24 / 1.0 m / 6.0 m / 1.0 m |
| 稳定域 | `r_pitch_up_deg` / `r_pitch_down_deg` / `r_roll_deg` | **+20° / 12° / ±10°** |
| cell | `min_points` / `max_cell_height_range` | 6 / 0.45 m |
| 坡度 | `slope_mode` | `directional` |
| 转向 | `steering_mode` / `lambda_min` / `lambda_max` | `sigmoid` / 0.20 / 2.00 |
| sigmoid | `sigmoid_k` / `sigmoid_center_frac` | 1.2 / 0.06 |
| 门控 | `flatness_threshold` / `min_path_cells` / `require_near_cell` | **0.92** / 2 / false |
| h | `h_mode` | `valid_mean` |
| DBSCAN | `dbscan_enabled` / `eps` / `min_samples` / `gap_threshold` | true / 0.35 m / 3 / 0.40 m |
| 速度 | `v_max` / `v_min` | 0.28 / 0.18 m/s |
| 转向控制 | `yaw_gain` / `max_yaw_rate` / `turn_in_place_angle` / `lookahead` | 1.6 / 0.8 rad/s / 1.1 / 1.0 m |
| 目标 | `goal_tolerance` / `goal_envelope` | 0.5 m / 0（关闭） |
| 滤波 | `theta_lpf` | 0.6 |
| 看门狗 | `failure_window` / `failure_displacement` / `failure_osc_count` / `failure_osc_angle_deg` / `failure_grace` | 10 s / 0.5 m / 3 / 90° / 5 s |
| 模式 | `drive_mode` / `control_mode` | `angle` / `direct`（`V` 直控，30 Hz） |
| 启动 | `startup_spin` / `startup_spin_timeout` | true（360° 建图）/ 60 s |
| 点云 | `max_point_range` / `min_point_range` / `warmup_frames` | 12.0 / 0.5 m / 10 |
| **SSLAM** | `map_res` / `map_half_extent` / `map_radius` | 0.15 m / 60 m / 15 m |
| 规划 | `a3d_voxel` / `control_rate_hz` | 0.20 m / **20 Hz** |
| **窗口** | `map_window_mode` / `map_window_dist` / `map_window_ticks` / `map_window` | **distance** / **10 m** / 400 / 40 s（仅 time） |
| ICP | `icp_mode` / `icp_iters` | `none` / 6 |

---

## 4. A3D-E：状态机、判据与参数（`src/a3d_nav/config/a3d_e_params.yaml`）

```
NAVIGATE --D1/D2/D3/D4--> ESCAPE(chain) --phase≥30° & goal-free--> NAVIGATE
                                      \--Tmax--> ABORT
NAVIGATE --dG≤R_arr--> ARRIVED
```

### 4.1 死锁检测（带“是否真有进展”门控）

| 判据 | 条件 |
| --- | --- |
| D1 合力塌缩 | `v_R < 0.05` 持续 3 s |
| D2 位置停滞 | 10 s 位移 <0.5 m（默认关闭） |
| D3 航向振荡 | 10 s 内相邻 `θ_R` 翻转 >90° ≥3 次，**且 15 s 内 `best_dist` 未刷新** |
| **D4 = 前向塌缩 + 进度门控** | 需同时满足：①前向半周 `h < 0.15`、`v_R < 0.5` 持续 `d4_frames=40` 帧；②以当前位姿为判定坐标点，连续 `progress_frames=300` 帧（20 Hz = 15 s）都不到 `progress_radius=2 m`。退出 ESCAPE 时 `reset_after_escape()` 复位判定点/θ 历史/D1/D4 计数，并给 `post_escape_frames=100` 帧宽限 |
| 宽限 | `detect_grace_frames=1200` 帧（20 Hz = 60 s，替代原来的 60 s 时间宽限） |

> 门控已改为**控制帧/里程计**而不是时间：D1 用 `d1_frames=60`（连续 60 帧
> `v_R<0.05`）、D2 用 `d2_window_frames=200`、D3 用 `d3_window_frames=200`
> （窗口内 θ 翻转 ≥3 次）且其“停滞”直接复用进度门控（不再用 `d3_stall_time`）。
> `d4_time`/`d4_stall_time`/`d3_stall_time` 仅保留为兼容字段，不再参与判定。
> 关于 100 帧：20 Hz 下 100 帧 = 5 s，而 3 m 以 0.28 m/s 需要 10.7 s，
> 100 帧内不可能达到 3 m，因此默认取 500 帧（25 s）；半径/帧数可在 YAML 调。

### 4.2 侧面 waypoint 链（V1.2 核心）

1. **A / G**：进入 ESCAPE 记 A，`phase0=atan2(A_y−G_y, A_x−G_x)`；G 为真实目标；
2. **侧向选择**：比较 GA 直线两侧 4–12 m 内可通行点数，选更开阔的一侧；
3. **随机 + 切向取点**：在 15 m SSLAM 自由点里，取同侧、相位进展 ≥2°、切向评分
   `score=|d·t̂|/|d|` 最高（前 3 名随机）；首点在最切向 25% 中随机；
4. **到点判定**：`vp_arrive=0.8 m`；
5. **终止**：`相位 ≥ phase_stop_deg(30°)` **且当前目标扇区 ±1 的 h > h_free(0.30)** →
   恢复原目标；否则继续同侧链；最多 20 点 / 300 s，超时 ABORT；
6. **目标扇区按当前 `goal_bearing` 计算**（转向后不失效，修复旧固定索引 bug）。

### 4.3 A3D-E 参数

| 类别 | 参数 | 值 |
| --- | --- | --- |
| 开关 | `escape_enabled` / `escape_selector` / `failure_watchdog` | true / `sa` / **false** |
| D1 | `d1_v_ratio` / `d1_frames` | 0.05 / **60 帧** |
| D2 | `d2_window_frames` | 200 帧（默认关闭） |
| D3 | `d3_window_frames` / `d3_angle_deg` / `d3_count` / 停滞 | 200 帧 / 90° / 3 / **进度门控** |
| **进度门控** | `progress_radius` / `progress_frames` | **2.0 m / 300 帧** |
| 宽限 | `detect_grace_frames` | **1200 帧** |
| D4 诊断 | `d4_forward_h` / `d4_v_ratio` | 0.15 / 0.50（仅诊断） |
| 候选/退出 | `h_min` / `h_free` / `exit_time` / `min_escape_time` / `min_escape_progress` | 0.20 / 0.30 / 2 s / 3 s / 0.2 m |
| 超时 | `max_escape_time` / `replan_interval` / `fail_max` | **300 s** / 5 s / 3 |
| 后向点 | `rear_point` / `vp_dist_min` / `vp_dist_max` | true / 2.5 / 12.0 m |
| 后向扇区 | `vp_angle_lo/hi` / `vp_angle_lo2/hi2` | 100–170° / 190–260° |
| 侧向/到点 | `vp_lateral_min` / `vp_arrive` | 3.0 m / 0.8 m |
| **相位链** | `phase_stop_deg` / `chain_step_deg` / `chain_max_points` | **30°** / **2°** / **20** |
| 能量 | `w_h` / `w_goal` / `w_rear` / `w_fail` / `w_stability` | 1.0 / 2.0 / **2.5** / 0.5 / 0.5 |
| SA | `sa_iterations` / `sa_gamma` / `sa_p0` / `sa_seed` | 40 / 0.90 / 0.80 / 7 |

能量：

```
E(i) = -( w_h·h_i + w_goal·cos(β_i-β_G) - w_rear·cos(β_i-β_G)
          + w_fail·c_i + w_stability·m_i )
```

`c_i` 为逃逸失败记忆，`m_i` 为径向 cell 的最小稳定裕度；SA 起点为能量最优扇区。

---

## 5. 仿真 / 接口 / 里程计

| 项 | 值 |
| --- | --- |
| 环境 | Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty (gz-sim 10.5) |
| 车体 | 190×280 mm，约 1.84 kg；履带中心距 150 mm、接地 130 mm、轮径 50 mm |
| 履带限幅 | 左 2.0 / 右 1.9 rps（≈0.314/0.298 m/s） |
| 雷达 | Mid-360 近似：640×32、10 Hz、0.1–40 m；光学中心 195 mm、前倾 5° |
| IMU | 200 Hz，雷达内置 |
| GNSS | 10 Hz，Beijing 参考点；水平噪声 ~0.9 m，高程 1.5 m |
| **真值里程计** | `/odom_true`（`gz-sim-odometry-publisher-system`，模型世界位姿，50 Hz）；A3D 用 `odom_topic:=/odom_true use_odom_twist:=false` |
| 旧 `/odom` | TrackedVehicle 按**履带指令速度**积分；打滑/卡住时仍前进，**不能作到达/卡住判据** |
| 凹形出生 | `spawn_z=2.75`（2.5 会埋履带约 5 cm） |
| 任务超时 | concave_26：300 s（A3D-E 链 300 s + 行驶余量，实际约 420 s 仿真） |

> 仿真 `/odom` 的“指令积分”特性是本项目 V1.1→V1.2 的关键教训：原先 concave 数据
> 出现“翻越 4 m 脊线”的假轨迹，就是因为 `/odom` 在机器人卡住时仍积到 25.9 m。
> 现在评估统一用 `/odom_true`，并把“真值位移”作为实验有效性检查。

---

## 6. 算法特点（V1.2 相对 V1.0/V1.1 的实质变化）

1. **15 m SSLAM + 6 m A3D 双层**：大范围图负责遮挡/绕行/记忆，小范围 A3D 负责
   path[SVD][CELL] 的局部可通行性与转向；A3D-E 的虚拟点从 15 m 图里取，不再受 6 m 场盲区限制。
2. **非对称重力学稳定域 20/12/10**：TFSI 分别用仰/俯/滚转上限；flatness 0.92
   保留 20°+10° 的角点；比旧的 10/5/5 更接近实车。
3. **硬可通行门控 + 截断**：任一路径遇到第一个不可通行 cell 即截断，不允许“强行爬坡”。
4. **距离窗口 SSLAM**：`map_window_mode=distance`，静止/慢速不再被时间窗清空；
   移动超过 10 m 才淘汰旧图，内存仍有界。
5. **真值评估**：仿真用 `/odom_true`；A3D 的 `use_odom_twist=false`，避免指令积分漂移。
6. **A3D-E 的“随机后向点 + 同侧相位链”**：
   - 先随机取后向两侧点，避免一上来就朝墙；
   - 同侧 waypoint 链把“绕行角度”当作目标：相位（GA/GB 夹角）达到 30° 才允许恢复；
   - 切向评分让每米里程换来的角度最大；
   - 侧向选择避免链起点落在脊线近角；
   - **目标扇区自由才退出**，确保完成 ESCAPE 后不再落回同一 trap。
7. **检测门控**：D3/D4 都要求“真的没有进展”，避免粗糙地形上的瞬时 h/θ 抖动误触发。
8. **安全**：ESCAPE 期间不放松 TFSI/坡度门控；找不到候选保持等待；300 s 超时 ABORT。

---

## 7. 实验结果（同一套 20/12/10、真值里程计、距离窗口、spawn 2.75）

### 7.1 concave_26 对照

| | A3D 基线 | A3D-E（V1.2） |
| --- | ---: | ---: |
| 最近目标距离 | **14.45 m** | — |
| 终点误差 | 14.45 m（FAILED） | **0.361 m（ARRIVED）** |
| 路径长度 | — | 57.5 m |
| 首次 ≤0.5 m | — | 344.7 s |
| 链点 / 终止相位 | — | **2 / 56.8°** |

A3D 在凹口 x≈11.5 m 震荡、看门狗 FAILED；A3D-E 从右侧绕过脊线后到达。

### 7.2 侧面链的阈值/取点演进

| 方案 | 链点 | 终止相位 | 路径 | 结果 |
| --- | ---: | ---: | ---: | --- |
| 2° 阈值 | 1–3 | 3.7–4.6° | — | 回到同一 trap（FAILED） |
| 10° 阈值 | 3 | 13.2° | — | 仍在 x≈11.4 m 再触发 D4 |
| 30° 非切向 | 8 | 30.9° | 70.3 m | 0.353 m ARRIVED（右侧） |
| 30° 切向（随机侧） | 2 | 38.6° | 55.7 m | 16.23 m STALLED（左侧） |
| 30° + 仅目标扇区自由 | 1 后无候选 | — | — | ABORT（脊线近角） |
| **30° + 侧向 + 切向 + 目标扇区自由** | **2** | **56.8°** | **57.5 m** | **0.361 m ARRIVED** |

结论：阈值必须覆盖障碍角宽度（本场景 ~27–30°）；切向取点提高角度效率；侧向选择
避免近角；目标扇区自由是“不再落回同一 trap”的最终保险。

### 7.3 E2 选择器消融 + V1.2 点链（`a3d_trap.sdf`）

| 组 | 路径 | 终点误差 | 状态 |
| --- | ---: | ---: | --- |
| ① A3D 原版 | 3.8 m | 18.39 m | FAILED |
| ② + greedy | 33.3 m | 34.12 m | STALLED |
| ③ + random | 24.5 m | 20.56 m | STALLED |
| ④ + SA（扇区） | 36.0 m | 35.72 m | STALLED |
| **⑤ A3D-E V1.2（点链）** | **46.8 m** | **0.36 m** | **ARRIVED** |

结论：正对陡丘时只换扇区选择器不够；V1.2 的侧向/切向/相位链/目标扇区自由
点链才能绕过并到达。数据与图：`thesis/ablation/data/selector_trap/`、
`thesis/ablation/figures/selector_trap/`。

### 7.4 E2 四组消融（a3d_trap，当前代码）

| 组 | 路径 | 终点 | 状态 |
| --- | ---: | ---: | --- |
| ① A3D | 3.7 m | 18.40 m | FAILED |
| ② + greedy 扇区 | 34.7 m | 35.85 m | STALLED |
| ③ + random 扇区 | 29.6 m | 20.81 m | 未到达 |
| **④ A3D-E** | **59.9 m** | **0.38 m** | **ARRIVED** |

四组中只有 A3D-E 到达；详见 `thesis/ablation/data/selector_trap_v2/README.md`。

### 7.5 E2 三类陷阱：A3D vs A3D-E V1.2

| 场景 | A3D | A3D-E V1.2 |
| --- | --- | --- |
| concave_32 | 20.47 m FAILED | **0.33 m ARRIVED**（3 点，42.2°） |
| slalom_28 | **0.36 m ARRIVED** | 16.59 m STALLED（**D4 误触发回归**） |
| occlusion_22 | 0.31 m ARRIVED | 0.28 m ARRIVED（未触发 ESCAPE） |

结论：凹形场景 V1.2 稳定成功；感知边界型不退化；**S 弯暴露 D4 误触发**，
需给 D4 增加“best_dist 无改善”的进展门控后重跑。详见
`thesis/ablation/data/e2/README.md` 与 `figures/e2/`。

### 7.6 其他已归档数据

| 数据 | 说明 |
| --- | --- |
| `docs/thesis/latest/` | 四场景（course/rolling/valley/slalom），**门控前**数据，需按当前代码重跑 |
| `docs/thesis/freq20/` | slalom 20 Hz、0.442 m 到达、单帧 28.9 ms（当时地图规模） |
| `docs/thesis/smoothness/` | actions vs direct V 的平顺性对比 |
| `docs/thesis/ablation/data/concave_26*` | 2°/10°/30°/切向/侧向的完整演进 |

> 注意：V1.2 的真值里程计、20/12/10、距离窗口尚未应用到四场景主表；论文的
> 主结果表应在同一配置下重跑。

---

## 8. 论文支撑图（均在 `docs/thesis/ablation/figures/`）

| 图 | 路径 |
| --- | --- |
| 最终成功：相位-时间（2 点链、30° 线、目标自由退出） | `side/phase_a3de.png` |
| 最终成功：3D 路径 + 2 个链点 | `side/path3d_a3de.png` |
| A3D 凹口 TFSH / SSLAM / CELL | `side/tfsf_a3d.png`、`side/slam_a3d.png`、`side/cell_a3d.png` |
| A3D-E 逃逸 TFSH / SSLAM / CELL | `side/tfsf_a3de.png`、`side/slam_a3de.png`、`side/cell_a3de.png` |
| A3D-E 虚拟点极坐标 | `side/virtual_point_a3de.png` |
| 30° 非切向 8 点链对照 | `chain30/phase_a3de.png`、`chain30/path3d_a3de.png` |
| 10° 阈值对照 | `chain10/phase_a3de.png`、`chain10/path3d_a3de.png` |
| 随机后向点 + 距离窗口 | `point/path3d_a3de.png`、`point/virtual_point_a3de.png` |

---

## 9. 快速复现（concave_26 最终成功）

```bash
cd ugv_tracked_sim
./build.sh
source install/setup.bash

ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 v_max:=0.28 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_side/debug/a3de \
  dump_every:=200 dump_max:=20 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_side/a3de.csv

# 出图
ros2 run a3d_nav plot_a3d_debug \
  --snapshot .../debug/a3de/snapshot_03.pkl \
  --out-prefix docs/thesis/ablation/figures/side/tfsf_a3de --which tfsf
MPLCONFIGDIR=$PWD/.mplconfig python3 docs/thesis/ablation/make_side_vis.py
```

A3D 基线（对照）：

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 v_max:=0.28 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_point/a3d.csv
```

---

## 10. 已知限制与下一步

1. **四场景主表未按 V1.2 重跑**：真值里程计、20/12/10、距离窗口、30° 链需要统一；
2. **仿真算力**：单帧 `evaluate` 44 ms（4.5k 点）、端到端 100–150 ms，20 Hz 在
   当前 VM 上被拖慢；部署到 RK3588 后需实测；
3. **侧面链的侧向选择**目前用“4–12 m 可通行点数”，对更复杂地形可改为
   SSLAM 边界/可通行面积/绕行余量；
4. **D2 仍默认关闭**；实车带电流反馈后再启用；
5. **四场景/8 任务消融**：目前只有 concave 一组完整演进，其余待跑；
6. **实车 UART/RK3588**：`lower_bridge` 串口模式尚未上真车验证。

---

## 11. 版本与提交记录

| 版本/提交 | 内容 |
| --- | --- |
| V1.0 / `7f0dfff` | A3D 七模块 + 20 Hz + 路径门控基线 |
| V1.1 / `7377d4b` | `/odom_true` 真值里程计、真值 concave 复核（A3D 只到 x=10.52 m） |
| V1.1 / `dd79368` | 20/12/10 稳定域、flatness 0.92、后半球偏置、论文图 |
| V1.2 / `de9040a` | 随机后向两侧点、SSLAM 距离窗口 |
| V1.2 / `7070241` | 同侧 waypoint 链 + 相位终止（2°） |
| V1.2 / `b5897f7` | 10° 阈值验证 |
| V1.2 / `232855e` | 30° 链首次绕过（8 点 / 70.3 m / 0.353 m） |
| V1.2 / `2fa312f` | 切向取点（2 点 / 55.7 m） |
| V1.2 / `51da259` | 侧向选择 + 目标扇区自由退出（**2 点 / 56.8° / 57.5 m / 0.361 m ARRIVED**） |
| V1.2 / `bfbe272` | 最终成功轮 TFSH/SSLAM/CELL/虚拟点图 |
| **V1.2.0 标签** | 本文件 + 上述全部改动 |
