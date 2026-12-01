# A3DE × FAST-LIO2 交接文档（阶段性）

> 日期：2026-12-01　分支：`Host_Computer_fastlio`　基线提交：`3b77e5b`
> 目标：把 A3D/A3D-E 的混合里程计与 2.5D 局部图替换为 FAST-LIO2 紧耦合 iEKF +
> 15 m 动态局部点云，并在当前 Gazebo 环境跑通代表性任务、保存数据、出过程图与
> 3D 轨迹图。

---

## 1. 一页结论

| 项 | 状态 |
| --- | --- |
| FAST-LIO 接入 / 编译 / 话题 / TF | ✅ 可用（`/lio/odometry` 10 Hz、`/lio/local_map` 5 Hz、`map→lio_body→base_link`） |
| 15 m 局部图 | ✅ 发布严格 ≤15.0 m 球；`max_r=14.99 m` |
| 代表性任务 | **3/5 ARRIVED**：boulder（真值 1.05 m）、corridor（0.48 m）、field（0.53 m） |
| 失败场景 | course（坡面 `no candidate` 停住）、slalom（平面急转 LIO y 漂 30 m，ATE 17 m） |
| 数据/图 | `runs/fastlio_eval/`（CSV、truth、console、meta）；`runs/fastlio_eval/figures/`（3D 轨迹、关键帧、SUMMARY） |
| 下一步 | 用已加入的 LIO-GNSS 位置约束重跑全部场景；处理 course 无候选与 slalom 平面退化 |

**重要口径**：这版不是“纯 LIO”。实验证明，在 `obst_*` 这类**平坦、少特征**世界里，
FAST-LIO 的 x/y 弱可观，纯 LIO 会漂 1–30 m。因此加了两层**GNSS 绝对位置校正**（都
可开关，见 §4）：A3D 用 GNSS 修正目标方位/距离；FAST-LIO 内部用平滑 GNSS 以 0.05
增益轻推位置。局部图、姿态与运动仍由 LIO 负责，不是把轮式里程计加回来。

---

## 2. 本轮排查与修复（按发现顺序）

1. **ikd-Tree `Build()` 崩溃**（`terminate called ... 'char const*'`，
   `ikd_Tree.cpp:326`）。原实现每 0.5 m/2 s flatten+Build 15 m 球；`Build()` 与
   ikd-Tree 内部重建线程冲突。
   → 改为：树只用 `Delete_Point_Boxes`（当前 `prune_tree_enable: false`，树随运行
   增长，发布图仍严格 15 m）；另维护世界系 `local_map_cloud`，每秒球裁剪 15.5 m
   + 0.2 m 体素。
2. **IMU 初始化把运动平均成陀螺零偏**。机器人落地/起转期间的样本被算进
   `mean_gyr`，EKF 随后把真实 yaw 速率当零偏扣掉，表现为航向只跟 10–50%。
   → 初始化只接受 `| |a|-9.81 |<0.8` 且 `|ω|<0.05` 的静止样本；实测
   `mean_gyr≈(-0.0001,-0.0005,-0.0004)`。
3. **陀螺/加速度权重**。平面场景 yaw 是唯一可观量，原 `gyr_cov=0.01` 被激光残差
   拉回。→ `gyr_cov=1e-6`、`b_gyr_cov=1e-12`、`acc_cov=1e-3`，yaw 误差从 ~50%
   降到 <0.05 rad（60 s 内）。
4. **启动/逃逸 360° 自转**。纯旋转在平面场景退化，LIO 会积分出 2–10 m 假位移，
   并让扫描控制器用错误 yaw 转 30 s+。→ `scan_enabled: false`、
   `scan_before_escape: false`；靠 `min_points: 4` 让 A3D 在静止首帧就能起步。
5. **近场/稀疏**。`r_min=1.0` 留 1 m 盲区；0.2 m LIO 图在 6 m 处每 1×0.57 m cell
   约 5 点。→ `r_min=0.6`、`min_points=4`。
6. **物理卡死检测**。规划端认为自由、车顶住墙角时 D1/D4 不触发。→
   `d2_enabled: true`、`detect_grace_frames: 200`（约 10–20 s）。
7. **GNSS ENU 单位 bug**。A3D 里 `radians(lon-lon0)*111320` 把米缩小 57 倍，导致
   GNSS 永远读 0.1 m、A3D 冲过目标 7 m。→ 改为 `(lon-lon0)*111320*cos(lat0)`。
8. **构建内存**。`laserMapping.cpp` 的 IKFoM 模板在 `-O3` 下要 ~2.2 GB，4 GB VM
   会被 OOM/杀。→ 该文件单独 `-O2`；构建用 `CMAKE_BUILD_PARALLEL_LEVEL=1`
   （约 4 分钟）。首次/full 构建约 8–14 分钟。

---

## 3. 当前数据流

```
/livox/lidar/points ─┐
/livox/imu ──────────┤
/gnss/fix ───────────┤（可选）
                     ▼
              fast_lio (C++ iEKF)
              ├─ TF map → lio_body → base_link（静态 5°）
              ├─ /lio/odometry（10 Hz，GNSS 轻推后）
              ├─ /lio/local_map（15 m 球，map 系，5 Hz）
              └─ /lio/cloud_registered{,_body}
                     │
        a3d_node：TF 位姿 + 局部图 → 6 m 重力水平车体系
        ├─ 目标方位/距离用 GNSS 校正（`use_gnss_goal`）
        └─ SS-Map → DBSCAN → SVD → TFSI/TFSH/TFSF → λ → v_R/θ_R
                     │
        /a3d/motion_setpoint → lower_bridge（V,l,r 30 Hz）→ Gazebo
```

---

## 4. 关键开关（当前值）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `a3d_params.yaml: use_gnss_goal` | `true` | A3D 用 GNSS 校正目标方位/距离；局部图/yaw 仍 LIO |
| `a3d_params.yaml: scan_enabled` | `false` | 纯旋转对 LIO 退化 |
| `a3d_params.yaml: r_min` | `0.6` | 原 1.0 m 盲区 |
| `a3d_params.yaml: min_points` | `4` | 0.2 m LIO 图密度 |
| `a3d_e_params.yaml: d2_enabled` | `true` | 物理卡死兜底 |
| `a3d_e_params.yaml: detect_grace_frames` | `200` | 短任务 |
| `lio_sim.yaml: gyr_cov / b_gyr_cov` | `1e-6 / 1e-12` | yaw 可信 |
| `lio_sim.yaml: acc_cov` | `1e-3` | 平移 |
| `lio_sim.yaml: gnss_aid_enable / gain` | `true / 0.05` | LIO 位置轻推 |
| `lio_sim.yaml: prune_tree_enable` | `false` | 避免 Build 崩溃；树随运行增长 |
| `a3d_voxel / control_rate_hz` | `0.20 / 20` | 实测 10–20 Hz |

---

## 5. 结果（真值来自 `/odom_true`，同步记录见 `truth.csv`）

| 场景 | 结果 | LIO 终点误差 | **真值终点误差** | ATE 均值/最大 | 仿真时长 |
| --- | --- | ---: | ---: | ---: | ---: |
| `obst_boulder` (12,0) | ARRIVED | 0.10 m | **1.05 m** | 1.27 / 2.16 m | 56.5 s |
| `obst_corridor` (15,2.5) | ARRIVED | 0.34 m | **0.48 m** | 0.44 / 0.65 m | 72.5 s |
| `obst_field` (14,0) | ARRIVED | 0.23 m | **0.53 m** | 0.09 / 0.21 m | 62.4 s |
| `a3d_course` (22,0) | STALLED | 12.52 m | 11.99 m | 3.46 / 8.29 m | 181.5 s |
| `obst_slalom3` (16,0) | STALLED | 13.18 m | 12.97 m | 17.47 / 41.58 m | 240 s |

> 注意：`boulder2` 是**已启用 LIO-GNSS 位置约束**后跑的；corridor/field 只用了 A3D 的
> GNSS 目标校正；course/slalom 是更早的纯 LIO 配置，失败不能完全归因于最终版本。

图：

- 3D 轨迹：`runs/fastlio_eval/figures/traj3d_<task>.png`（LIO 彩线 + 真值黑虚线 +
  障碍物/目标/ESCAPE 锚点）
- 关键帧：`keyframes_<task>.png`（3 帧：局部点云、24 扇区 TFSH、选中方向）
- 汇总：`summary.png`、`SUMMARY.md`

---

## 6. 失败诊断

### 6.1 `a3d_course`（坡面停住）

- 位置约 (10.2,-2.5)，真值在坡脚；LIO 已漂 ~5 m；A3D `cells=1/144`、`h=0`、
  `best=-1`，所有 path 因坡度/高差被截断，D4→“no candidate; hold”后不再动。
- 直接原因：LIO 位置跳变后局部图与当前位姿错位，加上坡面 flatness 门控把候选
  全部排除；A3D 没有“无候选时倒车”的兜底。
- 需要：LIO-GNSS 重跑验证；无候选时低速倒车/原地找路；评估是否放宽 20/12/10
  或对坡面使用更小的 cell。

### 6.2 `obst_slalom3`（平面急转，LIO y 漂 30 m）

- 真值 (11.9,2.5)，LIO (11.0,-29.8)，ATE 17.5 m；yaw 基本对，但平移积分在连续
  急转中跑飞。平面无 y 观测，IMU 侧向加速度误差被积分成巨大位移。
- A3D 的 GNSS 目标校正让 `dist` 仍指向目标，但**局部图已在漂移坐标系里**
  变形/丢失，规划不可靠，最终 4.8–7.4 m 未到达。
- 需要：LIO-GNSS 位置约束（已加，待重跑）；必要时把轮速作为**速度先验**
  （不是位置融合）或做 ZUPT/退化检测。

---

## 7. 复现

```bash
cd ugv_tracked_sim
source /opt/ros/lyrical/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 单任务（带真值记录）
OUT=$PWD/runs/fastlio_eval/obst_field/a3de_field
OUT_BASE=$PWD/runs/fastlio_eval TRUTH_LOG=$OUT/truth.csv DUMP_EVERY=120 \
  ./runs/run_one.sh obst_field a3de 260 field 7 auto 14 0

# 3D/关键帧/汇总
python3 runs/make_fastlio_report.py \
  --run runs/fastlio_eval/obst_field/a3de_field \
  --out runs/fastlio_eval/figures
```

`run_one.sh` 现在支持：`OUT_BASE`、`TRUTH_LOG`、`DUMP_EVERY`；开始前用
`runs/kill_stack.sh` 清理同域/同 partition 残留，避免旧 bridge 污染 LIO。

---

## 8. 主要文件

| 文件 | 说明 |
| --- | --- |
| `src/fast_lio/` | FAST-LIO2（vendored）+ 15 m 球 + GNSS 轻推 + 静态 IMU 初始化 |
| `src/a3d_nav/a3d_nav/a3d_node.py` | LIO 位姿/局部图、GNSS 目标校正 |
| `src/a3d_nav/a3d_nav/surface.py` | A3D-E 虚拟点采样的 2.5D 查询视图 |
| `src/a3d_nav/config/{a3d,a3d_e}_params.yaml` | 当前工作参数 |
| `runs/run_one.sh` / `kill_stack.sh` / `truth_log.py` | 运行、清理、真值记录 |
| `runs/make_fastlio_report.py` | 3D 轨迹、关键帧、SUMMARY |
| `docs/A3DE_FASTLIO_MIGRATION.md` | 架构迁移说明（V2） |

---

## 9. 下一步优先级

1. **用 LIO-GNSS 版重跑** boulder/corridor/field/course/slalom，确认 slalom 的
   y 漂是否被压到 <1 m；调 `gnss_gain`（0.02–0.1）和 A3D 的 GNSS 平滑。
2. **course 无候选**：加“无候选低速倒车/换向”兜底；检查坡面 cell/gate。
3. **slalom 退化**：若 GNSS 仍不足，加轮速速度先验或 ZUPT；或把局部图改为
   GNSS 对齐后的 2.5D 视图。
4. 重跑后重出 `runs/fastlio_eval/figures` 与 `SUMMARY.md`。
5. 把 `prune_tree_enable` 换成安全的 `Delete_Point_Boxes` 周期裁剪，支持长距离。

---

## 10. 环境/风险

- 4.1 GB 内存 + llvmpipe：Gazebo+LIO+3 个 Python 节点会把 20 Hz 拖到 5–10 Hz；
  `fast_lio` 的 `laserMapping.cpp` 必须 `-O2`，构建串行，否则 OOM。
- 同一 ROS 域残留的 `parameter_bridge`/`odom_tf` 会注入旧世界数据，导致 LIO
  看起来“漂移/崩溃”但实际是数据污染；每次实验前务必 `kill_stack.sh`。
- `prune_tree_enable: false` 时树随运行增长，只适合几十米级离线实验。
- 当前结果 3/5，**不能**宣称全场景 functional；交接以复现与下一步为主。
