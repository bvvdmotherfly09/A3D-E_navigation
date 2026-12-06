# V1.5 source vs V2 source 同条件对比（统一 A3D-E）

> 设计版本：v0.2（2026-12-06）
> 需求变更（相对 v0.1）：
> 1) 两套仿真 **GNSS 浮动误差统一 1.0 m**；
> 2) **到达阈值统一 1.0 m**；
> 3) **A3D/A3D-E 全部算法组件统一**，只保留两套底层必要兼容差异；
> 4) 两套的核心区别限定为 **localmap 算法 + 里程计**。
> 状态：**已实现并执行 Stage 0–2**；实际结果见
> [COMPARE_RESULTS.md](COMPARE_RESULTS.md)。实现采用进程内 source 适配器
> （`source:=localmap_v15|fastlio_m2`），而非两个独立 workspace。

---

## 0. 一页结论

1. **不再做"V1.5 整套栈 vs V2 整套栈"**。改成：
   **同一个 A3D/A3D-E 规划器 + 两个底层 source**：
   - `S15`：V1.5 的 `/odom` + IMU + `LocalMap`（0.15 m 2.5D）。
   - `S2`：V2 的 FAST-LIO2 + M1→M2（0.20 m 2.5D）+ ENU。
2. **A3D/A3D-E 只保留一份代码、一份参数**。V1.5 只保留它的 `local_map.py` 和
   odom/IMU 位姿；不再使用 V1.5 的 A3D-E（避免两套逃逸层混杂）。
3. **统一条件**：GNSS σ=1.0 m、`goal_tolerance=1.0 m`、`v_max=0.28`、
   `control_rate=16 Hz`、`scan_enabled=false`、`use_goal_router=false`、
   `LIO_RESET_ENABLE=false`、900 s、同世界/出生/目标/种子。
4. **唯一允许的两类底层差异**：
   - 位姿/里程计：S15 `/odom`+IMU vs S2 FAST-LIO+ENU；
   - 局部图：S15 `LocalMap` vs S2 M1→M2。
   其他（A3D 七模块、A3D-E 状态机/参数、控制、下位机、到达判定、CSV）全同。
5. **A3D-E 取"最新功能超集 + 保守时序参数"**（详见 §3）：以当前 V2
   `a3d_e_core.py` 为唯一实现，保留盲逃逸/close-goal/goal-side/nested/D2，
   但把 `detect_grace_frames`、`phase_stop`、`chain_max`、`vp_dist_max`
   取两者中更保守的值。Stage 0 先在 `trap`/`obst_field`/`concave(seed1)`
   验证这套统一参数，再冻结跑主矩阵。
6. **1 m 到达 + 1 m GNSS 会把"规划系到达"和"真值到达"分开**：
   S2 的 ENU 误差约 0.5–1 m，严格"真值 ≤1 m"可能临界；报告
   `planner_arrived` 与 `truth_arrived` 两个口径，不混用。

### 0.1 历史数字不要直接拿来做基线

- tag `v1.5` 的 `runs/run_one.sh` 用 `/odom_true` + `use_odom_twist=false`
  （`runs/REPORT.md` 第 5 行），这是**真值位姿**，不是算法输入。
- tag v1.5 的 `runs/REPORT.md` 里 concave `a3de_s1/s2` 是 STALLED/ABORT，
  只有 `s3` ARRIVED；3/3 的 `a3de_v14_1/2/3` 是 **V1.4** 臂。
  `docs/V2_CONCAVE_FAILURE.md` 把 "V1.5 3/3" 作为基线，标签与 tag 记录不一致。
- 本方案的 `S15` 是 **V1.5 localmap/odom + 统一 A3D-E** 的新组合，
  不是历史 V1.5 栈；历史 0.37/0.39/0.43 m 不能作为 S15 的基线。
  所有主对比数字必须本次重跑。

---

## 1. 需求与判定

| 需求 | 实现 |
| --- | --- |
| GNSS 浮动误差 1.0 m | 当前 URDF 的水平噪声改为 `9.0e-6 deg`（≈1.0 m）；V2 launch `gnss_sigma=1.0` |
| 到达阈值 1.0 m | 两套共用 `goal_tolerance=1.0`；A3D-E 的 `EscapeParams.goal_tolerance` 同步 |
| A3D-E 全部组件统一 | 只保留当前 V2 的 `a3d_core.py` / `a3d_e_core.py` / `a3d_e_node.py` 一份 |
| 只保留底层兼容差异 | source 适配层：`S15` 的 LocalMap+odom，`S2` 的 FAST-LIO+M2+ENU |
| 核心区别 | 局部图算法 + 里程计；其他条件固定 |

**判定口径**（预注册）：

- `planner_arrived`：`run.csv` 终端 `state=ARRIVED` 且 `dist<=1.0`。
- `truth_arrived`：`truth.csv` 终点真值距目标 `<=1.0 m`。
- `mission_success`：两者同时满足。
- 另报 `min_truth_dist`（全程最小真值距离），避免"最后被拉回"漏判。
- 1 m GNSS 下 `truth_arrived` 是严格口径；若两套都难达到，报告
  `planner_arrived` 与真值误差分布，不擅自放宽。

---

## 2. 统一架构

### 2.1 总体

```text
                    ┌─ S15 source ─────────────────────────────┐
/livox/lidar/points ┤  /odom + /imu → LocalMap(0.15m) → pose+world map
/livox/imu          │                                          │
                    └──────────────────────────────────────────┘
                                      │
                    ┌─ S2 source ──────────────────────────────┐
/livox/lidar/points ┤  FAST-LIO2 → M1 → surface_builder → M2      │
/livox/imu          │  + ENU EKF(/gnss/fix) → pose+world map    │
/gnss/fix           └──────────────────────────────────────────┘
                                      │
                                      ▼
                    Common planner: A3D + A3D-E（唯一一份）
                    /a3d/motion_setpoint → lower_bridge → 履带
```

**关键点**：source 只负责两件事：
1. 给出当前 `pose=(x,y,z,yaw)`（在 source 自己的规划系）；
2. 给出同一坐标系下的 **world-frame 2.5D 点云**（重力对齐）。
后面的 SS-Map/DBSCAN/SVD/TFSH/TFSF/λ/力、D1–D4、SA、虚拟点、链、
nested escape、盲逃逸、close-goal、goal-side 全部是**同一份代码**。

### 2.2 Source 接口（进程内，推荐）

不另起 ROS 话题，避免时间戳/队列差异。用一个纯 Python 适配器：

```python
class SourceBase:
    frame: str                 # 'odom'(S15) / 'enu'(S2)
    def pose(self): ...        # (x, y, z, yaw)
    def world_points(self): ...# Nx3, 与 pose 同 frame, 重力对齐
    def status(self): ...      # dict: source/health/map_points/map_age/stamp
    def wants_scan(self): ...  # 统一 False（见 §4）
```

- `a3d_node` 的 `source` 参数选择 `localmap_v15` / `fastlio_m2`；
- `a3d_node` 只保留一个 `_control_step()`：取 `source.pose()` 与
  `source.world_points()`，`map_to_level_body()` 后调用 A3D；
- `a3d_e_node` 继承同一 `a3d_node`，只覆盖 `evaluate_planning`；
- V1.5 的 `local_map.py` 复制为 `a3d_nav/local_map_v15.py`，
  只被 `SourceV15` 使用；V2 的 M2/TF 只被 `SourceV2` 使用。

### 2.3 S15 source（V1.5 底层）

- 订阅：`/livox/lidar/points`、`/livox/imu`、`/odom`。
- 位姿：`/odom` twist 积分（`use_odom_twist=true`）+ IMU yaw
  + `LocalMap.register`（`icp_mode=none`，与 V1.5 发布口径一致）。
- 图：`LocalMap` 0.15 m、R=15 m、距离窗 10 m；`extract()` 得到 body 点云，
  再按 `pose` 转到 `odom` 世界系（只绕 yaw + 平移，z 保留）。
- 输出：`pose=(x,y,z,yaw)`、`world_points`、`map_stats`。
- **不使用 GNSS**；`frame='odom'`，起点为出生点。

### 2.4 S2 source（V2 底层）

- 订阅：TF `enu<-base_link`、`/a3d/local_surface`（M2）、`/gnss/align`。
- 位姿：TF 的 `enu<-base_link`（FAST-LIO + ENU EKF）。
- 图：M2 点云（`enu`，0.20 m，15 m）。
- 输出：`pose`、`world_points`、`health`。
- `frame='enu'`；GNSS 1.0 m。

### 2.5 坐标系与目标

- 两套都在出生点 `(0,0)`、yaw=0 启动；`goal=(26,0)`（concave）在
  各自 source frame 里数值相同，物理点相同。
- 启动对齐门控：前 5 s `|planner_pose - truth_pose| < 0.5 m`、
  `|yaw| < 3°`；否则该 run 标记 `FRAME_MISMATCH`，不进统计。
- `map_to_level_body()` 只用 yaw；两套 world 点云必须重力对齐。

---

## 3. A3D/A3D-E 统一版本

### 3.1 选型

- **代码**：当前 V2 的 `a3d_core.py` / `a3d_e_core.py` / `a3d_e_node.py`
  （功能超集，含盲逃逸、close-goal、goal-side、nested escape、D2）。
- **理由**：
  1. V1.5 A3D-E 是 V2 的子集；用 V2 代码可以向下兼容（用参数关掉新特性），
     反之则要移植；
  2. 盲逃逸/D2 是"全 cell 不可通行/物理卡死"的兜底，属于稳定性组件；
  3. 只保留一份代码，避免"两套逃逸层"混杂，符合"全部组件统一"。
- **不使用 V1.5 的 `a3d_e_core.py` / `a3d_e_node.py`**；V1.5 只贡献
  `local_map.py` 和 odom/IMU 底层。

### 3.2 统一参数（两套完全相同）

| 类别 | 参数 | 统一值 | 说明 |
| --- | --- | ---: | --- |
| 控制 | `v_max` / `v_min` | 0.28 / 0.18 | 同底盘 |
| 控制 | `control_rate_hz` | 16.0 | V2 默认；V1.5 按 16 Hz 折算帧窗口 |
| 到达 | `goal_tolerance` | **1.0** | 两套共用 |
| A3D | `n_sectors` / `r_max` / `cell_size` | 24 / 6.0 / 1.0 | 不变 |
| A3D | `r_min` / `min_points` | **0.6 / 4**（待 Stage 0 确认） | 与图密度相关，见 §8 风险 4 |
| A3D | `robot_width` / `max_cell_height_range` | 0.57 / 0.45 | 不变 |
| A3D | `flatness_threshold` / `min_path_cells` | 0.92 / 2 | 不变 |
| A3D-E | `d1` | 0.05 / 3.0 s | 不变 |
| A3D-E | `d2_enabled` | **true** | 物理卡死兜底（V2） |
| A3D-E | `detect_grace_frames` | **960**（16 Hz×60 s） | 介于 V1.5 1200/20 Hz 与 V2 200/20 Hz 之间，偏保守 |
| A3D-E | `phase_stop_deg` | **30.0** | 取 V1.5 保守值 |
| A3D-E | `chain_max_points` | **20** | 取 V1.5 保守值 |
| A3D-E | `vp_dist_max` | **12.0** | 取 V1.5 保守值 |
| A3D-E | `close_goal_*` | 15 / 1.0 / 12 | 开启（V2） |
| A3D-E | `goal_side_*` | 35–100°, 4–12 m, dz[-0.8,0.6] | 开启（V2） |
| A3D-E | `blind escape` | 开启 | 全 cell 不可通行时仍移动 |
| A3D-E | `nested_escape` | true / level 2 / resets 3 | 不变 |
| A3D-E | `w_h/w_goal/w_rear/w_fail/w_stab` | 1/2/2.5/0.5/0.5 | 不变 |
| A3D-E | `sa_*` | 40/0.90/0.80 | 同 seed |
| 扫描 | `scan_enabled` | **false** | 两套统一关闭（见 §8 风险 5） |
| 任务 | `use_goal_router` | false | 主对比不用航点 |
| 看护 | `LIO_RESET_ENABLE` | false | 避免 reset 清 ESCAPE；两套一致 |

> **禁止**：S15 与 S2 使用不同的 A3D/A3D-E 参数。Stage 0 只能调整
> **两套共用的**统一值；不能出现 "V1.5 grace=1200、V2 grace=200"。

**帧窗口换算**：A3D-E 的窗口大多是"帧数"。以 20 Hz 为参考统一折算到 16 Hz
（×0.8）：`d1_frames 48`、`d2_window_frames 160`、`d3_window_frames 160`、
`progress_frames 240`、`d4_frames 32`、`vp_progress_frames 160`、
`detect_grace_frames 960`。这样两套的"秒数"一致，不受控制频率影响。

**位姿预测层**：两套共用同一 `pose_predict`（V2 的 fr1/fr2 解耦），
source 只提供 10 Hz 锚点位姿；`predict_max_correction=0`（硬锚定）两套一致。
若 Stage 0 发现 S15 的 odom 已被积分、与预测器重复，则两套一起关预测器，
不允许只关一套。

### 3.3 唯一允许的 source 配置差异

| 项 | S15 | S2 | 说明 |
| --- | --- | --- | --- |
| `source` | `localmap_v15` | `fastlio_m2` | 适配器选择 |
| `frame` | `odom` | `enu` | 位姿/目标坐标系 |
| 图分辨率 | 0.15 m | 0.20 m | 属于 localmap 算法差异 |
| 图半径/窗 | 15 m / 10 m | 15 m | 属于 localmap 算法差异 |
| 图输入 | LiDAR 每帧插栅格 | M1→M2 | 核心差异 |
| 位姿输入 | `/odom`+IMU | FAST-LIO+ENU | 核心差异 |
| GNSS | 不订阅 | 1 Hz 门控 | 属于里程计/全局层差异 |
| `r_min/min_points` | 若必须不同，记为 map-compat 常量 | 同左 | 见 §8 风险 4 |

---

## 4. 仿真条件（两套完全一致）

| 项 | 值 | 说明 |
| --- | --- | --- |
| 世界 | `a3d_concave.sdf` 等同一文件 | 同哈希 |
| 出生 | `(0,0,auto)`，yaw=0 | 同一高度图采样 |
| 目标 | concave `(26,0)` | 同一物理点 |
| GNSS | URDF `stddev=9.0e-6 deg` ≈1.0 m；V2 `gnss_sigma=1.0` | V1.5 不消费 GNSS，但传感器同 |
| 控制 | `drive_mode=angle`、`control_mode=direct`、`v_max=0.28` | 同 lower |
| 控制频率 | 16 Hz | 两套同 |
| 到达 | `goal_tolerance=1.0` | 两套同 |
| 扫描 | `scan_enabled=false` | 两套同 |
| 任务 | `use_goal_router=false` | 两套同 |
| P1 | `LIO_RESET_ENABLE=false` | 两套同 |
| 预算 | 900 s | V1.5 可能 400–600 s |
| 运行 | 单实例、headless、顺序 | 4.3 GB 内存 |
| 重复 | 每格 3 seeds；`sa_seed` 相同 | 非完全确定 |

**启动门控**：两套都等 `warmup` + 5 s 静止；`t0` 取首帧 `v>0.01`。
V1.5 source 的 LocalMap warmup 10 帧只影响建图，不提前发指令。

---

## 5. 实验矩阵

### 5.1 Stage 0：统一参数验证（先做）

| 世界 | seed | source | 预算 | 目的 |
| --- | ---: | --- | --- | --- |
| `obst_field` | 7 | S15/S2 | 120 s | source 契约、TF、图、无 NaN |
| `trap` | 7 | S15/S2 | 300 s | 盲逃逸/D2 是否误触发 |
| `concave` | 1 | S15/S2 | 900 s | 长跑、A3D-E 统一参数 |

- 通过标准：两套都能起栈、pose/map 同帧、无 `FRAME_MISMATCH`、
  A3D-E 不出现"健康时误 ESCAPE/ABORT"。
- 若不通过，只改**共用**参数（如 `detect_grace_frames` 960→1200），
  不改 source 算法；改完重跑 Stage 0，冻结。

### 5.2 Stage 1：主对比

| 世界 | seeds | source | 预算 | 组数 |
| --- | --- | --- | --- | ---: |
| `concave` | 1,2,3 | S15/S2 | 900 s | 6 |

### 5.3 Stage 2：广度

| 世界 | seeds | source | 预算 | 组数 |
| --- | --- | --- | --- | ---: |
| `obst_field` | 1,2 | S15/S2 | 300 s | 4 |
| `obst_slalom3` | 1,2 | S15/S2 | 300 s | 4 |
| `a3d_course` | 1,2 | S15/S2 | 600 s | 4 |

### 5.4 Stage 3：归因诊断（可选）

| 臂 | 改什么 | 回答 |
| --- | --- | --- |
| `S15_truth` | S15 的 `/odom` 换 `/odom_true` | 里程计误差贡献（同局部图） |
| `S2_lio_only` | S2 不用 ENU，位姿/图都在 LIO `map` 系 | ENU/GNSS 层贡献 |
| `S15_scan_on` | S15 开 360° scan | 扫描对 LocalMap 的贡献 |
| `S2_m2_raw` | S2 用 M1 直喂 A3D（不经 M2） | M2 2.5D 的贡献（若可做） |

这些不是主对比，只用于解释主结果；不要求全跑。

**总量**：Stage 0 6 + Stage 1 6 + Stage 2 12 = 24 组；Stage 3 按需。
每组 2–10 min，顺序跑约 3–6 h。

---

## 6. 指标

| 类别 | 指标 | 来源 |
| --- | --- | --- |
| 到达 | `planner_arrived`、`truth_arrived`、`min_truth_dist` | run+truth |
| 时间 | 仿真到达时间、wall、首帧运动到到达 | run+truth |
| 路径 | 真值路径长度、平均速度 | truth |
| 精度 | A3D−真值（均值/最大/终点）、ATE RMSE、RPE/10 m | run+truth |
| 逃逸 | ESCAPE 次数/时长、D1–D4、L1/L2/restart、ABORT | escape.csv |
| 图 | 15 m 覆盖、与高度图 RMSE、M2/LocalMap 点数/构建时间 | debug/status |
| 健康 | M2 freeze、LIO reset、`No Effective Points`、跳变拒绝 | console |
| 计算 | RTF、CPU%、RSS、A3D 处理时间 | /stats+ps |

**成功定义**：`mission_success = planner_arrived && truth_arrived`。
1 m GNSS 下若 `truth_arrived` 普遍失败，仍报 `planner_arrived` 与
真值误差分布，不修改阈值。

---

## 7. 实施步骤

1. **建一个 compare 分支/工作区**（不要两个 workspace 同名包）：
   - 当前 `a3d_nav` 加 `source` 参数与 `SourceBase`；
   - 复制 V1.5 `local_map.py` → `local_map_v15.py`；
   - 新增 `source_v15.py`（odom/IMU/LocalMap）与 `source_v2.py`（TF/M2）；
   - `a3d_node` 的 map/pose 获取改为 `source.*`；
   - `a3d_e_node` 不变（继承）。
2. **统一参数**：`a3d_params.yaml` / `a3d_e_params.yaml` 只保留一套；
   source 专属参数放 `source_v15.yaml` / `source_v2.yaml`。
3. **统一 launch**：`a3d_compare.launch.py source:=v15|v2`；
   v15 只起 sim+node+lower；v2 起 sim+fast_lio+enu+surface+node+lower。
4. **URDF**：GNSS 水平 `stddev=9.0e-6`，两套同一份。
5. **单测**：
   - `local_map_v15` 的 body→world 变换、pose 对齐；
   - `SourceV2` 的 TF/图时间戳；
   - 同一 `pose+world_points` 喂 common planner，输出一致（parity）；
   - 现有 101 测试不回归。
6. **runner**：`runs/compare/run_stack.sh --source v15|v2 ...`；
   truth logger、watchdog、meta（source/commit/config hash）。
7. **analyzer**：统一 CSV 列；插值 truth；输出 summary + 图。
8. **Stage 0** → 冻结参数 → Stage 1/2 → Stage 3。

**预计改动量**：`source_v15.py` 250–350 行，`source_v2.py` 100–150 行，
`a3d_node` 适配 150 行左右；Python 为主，无 C++ 重编译。

---

## 8. 预测问题与对策

| # | 问题 | 症状 | 对策 |
| ---: | --- | --- | --- |
| 1 | **V1.5 source 移植风险** | 位姿/图不同步、A3D 输入空、轨迹异常 | 先把 `LocalMap` 单独跑通，publish pose+world 点云，再接 planner；加 parity 测试 |
| 2 | **A3D-E 统一参数不适合 S15** | S15 健康时误 ESCAPE/ABORT | Stage 0；只调共用值（grace/phase/chain/vp），不调单套 |
| 3 | **1 m 到达 + 1 m GNSS** | S2 规划系到 1 m，真值 1.5–2 m | 分开报 `planner_arrived`/`truth_arrived`；不偷偷放宽 |
| 4 | **`r_min/min_points` 与图密度耦合** | S15 近场无点、S2 近场稀疏 | Stage 0 选共同值（0.6/4 或 1.0/6）；若必须不同，明确记为 map-compat 常量 |
| 5 | **scan 统一关闭** | S15 图不完整、起步差 | Stage 0 对比 scan off/on；主对比固定 off，scan on 只做诊断 |
| 6 | **V1.5 不消费 GNSS** | 1 m GNSS 对 S15 无影响，S2 受影响 | 说明这是里程计差异；1 m 下影响小；不归因于 localmap |
| 7 | **世界/URDF 不一致** | GNSS 仍是 5 m 或 0.9 m | 统一 URDF `9e-6`；两套同一文件哈希；`ros2 param get` 确认 |
| 8 | **两套 A3D-E 代码残留** | 改了 V1.5 的 a3d_e_core，结果不一致 | 删除/不引用 V1.5 A3D-E；只保留一份 common code |
| 9 | **帧/目标不一致** | 两套轨迹整体平移/旋转 | spawn 0/0/yaw 0；前 5 s 对齐门控；goal 同物理点 |
| 10 | **时间戳/频率** | 图比位姿旧，A3D 用错帧 | 同 sim time；source status 记录 map_age/pose_age；planner 丢弃过期图 |
| 11 | **M2 freeze/ENU 重锚** | S2 地图短暂停更 | 记录 health/freeze；这是 S2 底层行为；与 S15 连续图区分 |
| 12 | **FAST-LIO 平地退化** | S2 在 obst_field/slalom 漂 | 主结论放 concave；平地只作广度；记录 `No Effective Points` |
| 13 | **1 m 到达过严** | 两套都 timeout/ABORT | 先 Stage 0 看可达性；若两套都难，报告分布，不改阈值 |
| 14 | **V1.5 odom 长时漂移** | 500 s 后目标偏 1–2 m | 真值 ATE；S15_truth 诊断；必要时缩短/分段 |
| 15 | **构建/内存** | fast_lio OOM | 已构建；改 C++ 时 `JOBS=1`；单实例 |
| 16 | **`pkill` 误杀** | supervisor/runner 被杀 | 按 domain/partition；脚本清理 |
| 17 | **非确定性** | 同 seed 波动 | 3 seeds；同 SA seed；报 RTF；不夸大单次 |
| 18 | **历史基线标签** | 误用 V1.4 的 3/3 当 V1.5 | 本方案不引用旧数字；S15 是新统一栈，重跑 |

---

## 9. 预期结果（校准用）

- **S15 vs S2 在 concave**：S15 的 0.15 m LocalMap 更密，可能更抗脊脚；
  S2 的 M2 更"干净"但有 LIO 退化/冻结。若 S2 仍差，说明问题在
  FAST-LIO/M2，而不是 A3D-E。
- **平地**：S2 的 FAST-LIO+ENU 可能更稳（V1.5 odom 长时漂移）；
  S15 也可能因 localmap 密而好。没有先验结论。
- **1 m 到达**：两套都可能出现"规划系到 1 m、真值 1–2 m"；
  这正是 `planner_arrived` vs `truth_arrived` 要分开的原因。
- **A3D-E 统一后**：若 S15 与 S2 的差异仍然大，差异只能来自
  localmap/odometry；这正是本实验想回答的。

---

## 10. 待确认决策

1. **A3D-E canonical 代码**：用当前 V2（推荐）还是 V1.5？
2. **scan**：两套统一 off（推荐）还是 S15 保留 on（作为 localmap 差异）？
3. **`r_min/min_points`**：统一 0.6/4（推荐先试）还是允许 source 级
   map-compat 常量？
4. **成功口径**：`planner_arrived` 1 m 即成功，还是必须 `truth_arrived` 1 m？
5. **Stage 3 诊断**：是否做 `S15_truth` / `S2_lio_only`？
6. **seeds**：concave 3 个够不够（n=3 只能看趋势）？

---

> **一句话**：把 A3D-E 收敛成一份代码、一套参数；V1.5 只留
> `local_map.py`+`/odom`+IMU，V2 只留 FAST-LIO+M2+ENU；GNSS 1 m、
> 到达 1 m；先 Stage 0 验证统一参数，再跑 concave 3 seeds。
> 这样两套的差异才能被解释为"局部图 + 里程计"。
