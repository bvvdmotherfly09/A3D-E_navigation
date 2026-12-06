# V1.5 source vs V2 source：统一 A3D-E 执行结果

> 执行日期：2026-12-06/07
> 代码：`feat/enu-b2` + 本次 source 统一改动（随本报告提交）
> 数据：`runs/compare/`，汇总：[summary.csv](../runs/compare/summary.csv)
> 设计：[COMPARE_V15_V2.md](COMPARE_V15_V2.md)
> 口径：GNSS 1.0 m、`goal_tolerance=1.0 m`、`v_max=0.28`、16 Hz、scan off、
> `goal_router` off、`LIO_RESET_ENABLE` off、truth 只记录。
> 成功：`planner_arrived` = 终端 ARRIVED 且规划系 `dist<=1.0`；
> `truth_arrived` = 真值终点距目标 `<=1.0`；`mission_success` = 两者同时。

---

## 0. 一页结论

1. **统一改造已完成并跑通**：A3D/A3D-E 只有一份代码/一套参数；V1.5 只保留
   `local_map_v15.py` + `/odom`/IMU 位姿（[source_v15.py](../src/a3d_nav/a3d_nav/source_v15.py)），
   V2 保留 FAST-LIO2 + M1→M2 + ENU。两套用同一个
   [a3d_e_node](../src/a3d_nav/a3d_nav/a3d_e_node.py)。
2. **concave（核心场景）**：S15（V1.5 localmap/odom）**2/3 规划系到达**，
   严格真值 1 m **1/3**；S2（FAST-LIO/M2/ENU）**0/3**。
   - S15 s1：规划 0.886 m，真值 1.013 m（差 1.3 cm 未过严格 1 m）；
   - S15 s2：规划 0.945 m，真值 0.975 m（成功）；
   - S15 s3：ABORT，19.1 m；
   - S2 s1/s2/s3：LOW_FORCE / STALLED，10.4–13.9 m。
3. **平地/短任务**：两套都强。
   - `obst_field`：S15 3/3，S2 3/3；
   - `obst_slalom3`：S15 2/2，S2 1/2（s2 在 3.34 m 停住）；
   - `a3d_course`：S15 2/2，S2 1/2（s1 在 8.4 m 停住）。
4. **trap**：两套都未到达（S15 18.4 m，S2 18.4 m）；不是本次主结论，
   但说明统一 A3D-E 在 trap 上并不稳，需要单列。
5. **A3D−真值**：S15 平地 0.001–0.013 m、concave 0.13–0.28 m；
   S2 平地 0.30–0.39 m、concave 0.41–0.49 m。S2 的 ENU/GNSS 误差更大，
   与 1 m GNSS 一致。
6. **一句话**：在同一个 A3D/A3D-E 下，V1.5 的 localmap+/odom 在 concave/坡面
   明显比当前 FAST-LIO+M2+ENU 稳；V2 的短板仍是 LIO 退化时的局部图/位姿，
   不是 A3D-E。

---

## 1. 统一实现

### 1.1 代码

| 文件 | 作用 |
| --- | --- |
| [a3d_node.py](../src/a3d_nav/a3d_nav/a3d_node.py) | 增加 `source` 参数；公共控制/A3D 循环；`_pose_from_source()` |
| [source_v15.py](../src/a3d_nav/a3d_nav/source_v15.py) | V1.5 `/odom`+IMU+LocalMap → pose + world 点云 |
| [local_map_v15.py](../src/a3d_nav/a3d_nav/local_map_v15.py) | 从 tag `v1.5` 复制的 2.5D LocalMap（0.15 m） |
| [surface_builder.py](../src/a3d_nav/a3d_nav/surface_builder.py) | M1→M2；冻结时继续重发缓存 M2（修复 A3D 超时） |
| [a3d_compare.launch.py](../src/a3d_nav/launch/a3d_compare.launch.py) | `source:=localmap_v15|fastlio_m2` 统一 launch |
| [run_compare.sh](../runs/compare/run_compare.sh) | 统一 runner，truth/watchdog/meta |
| [analyze.py](../runs/compare/analyze.py) | 汇总 `summary.csv` |

V1.5 的 `a3d_e_core.py` / `a3d_e_node.py` **没有使用**；A3D/A3D-E 只保留当前 V2
的一份实现。

### 1.2 统一条件

| 项 | 值 |
| --- | --- |
| GNSS | URDF `9.0e-6 deg` ≈1.0 m；V2 `gnss_sigma=1.0` |
| 到达 | `goal_tolerance=1.0`（两套共用） |
| 控制 | `angle+direct`，`v_max=0.28`，16 Hz |
| 扫描 | `scan_enabled=false`（两套） |
| 任务/看护 | `use_goal_router=false`，`LIO_RESET_ENABLE=false` |
| 预算 | 300–900 s（按世界） |
| 重复 | concave 3 seeds；平/坡 2 seeds |

### 1.3 A3D-E 统一参数

- 代码：当前 V2 超集（盲逃逸、D2、close-goal、goal-side、nested）。
- 关键统一值：`detect_grace_frames=960`（16 Hz×60 s）、
  `phase_stop_deg=30`、`chain_max_points=20`、`vp_dist_max=12`、
  `d1_frames=48`、`progress_frames=240`、`vp_progress_frames=160`、
  `goal_tolerance=1.0`。
- `r_min=0.6`、`min_points=4` 两套相同（Stage 0 未发现 S15 近场不可用）。

### 1.4 测试

- `colcon test --packages-select a3d_nav`：**106 tests, 0 failures**。
- 新增 `test_source_v15.py` 4 例（body→world 变换）。

---

## 2. 结果

### 2.1 concave（goal 26,0；900 s）

| source | seed | 终端 | 规划距目标 | 真值距目标 | A3D−真值 | mission | 时间 |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| S15 | 1 | ARRIVED | 0.886 | **1.013** | 0.132 | 0 | 519 s |
| S15 | 2 | ARRIVED | 0.945 | **0.975** | 0.140 | 1 | 405 s |
| S15 | 3 | STALLED | 19.125 | 19.285 | 0.278 | 0 | 549 s |
| S2 | 1 | LOW_FORCE | 10.567 | 10.433 | 0.408 | 0 | 268 s |
| S2 | 2 | STALLED | 13.731 | 13.893 | 0.455 | 0 | 803 s |
| S2 | 3 | STALLED | 10.916 | 11.068 | 0.487 | 0 | 191 s |

- S15 规划到达 **2/3**，严格真值 **1/3**（s1 只差 1.3 cm）。
- S2 **0/3**，全部在 (15–18, −1..+10) 附近停住/ABORT。
- S15 的 s3 进入西侧/北侧陷阱，4 次 escape restart 耗尽后 ABORT。

### 2.2 平地/短任务

| 世界 | source | 成功 | 规划距目标（各 seed） | 真值距目标 | A3D−真值 |
| --- | --- | ---: | --- | --- | --- |
| obst_field | S15 | 3/3 | 0.98 / 0.92 / 0.92 | 0.95 / 0.92 / 0.92 | 0.001–0.013 |
| obst_field | S2 | 3/3 | 0.95 / 0.97 / 0.90 | 0.65 / 0.61 / 0.53 | 0.30–0.39 |
| obst_slalom3 | S15 | 2/2 | 0.92 / 0.91 | 0.92 / 0.91 | 0.001 |
| obst_slalom3 | S2 | 1/2 | 0.91 / 3.44 | 0.66 / 3.34 | 0.33 / 0.17 |
| a3d_course | S15 | 2/2 | 0.93 / 0.93 | 0.96 / 0.97 | 0.04 |
| a3d_course | S2 | 1/2 | 0.73 / 8.36 | 0.10 / 8.41 | 0.64 / 0.27 |

- S15 在 7 个平地/坡面 run 中 7/7 规划到达；S2 5/7。
- S2 的失败点：slalom s2 在 3.34 m 停住；course s1 在 8.4 m 停住
  （min truth 2.16 m）。
- 平地 `A3D−真值`：S15 ~0.001–0.013 m（`/odom` 在短程几乎等于真值）；
  S2 0.30–0.64 m（FAST-LIO+ENU 的 1 m GNSS 误差）。

### 2.3 trap（300 s，goal 22,0）

| source | 终端 | 规划距目标 | 真值距目标 | 说明 |
| --- | --- | ---: | ---: | --- |
| S15 | wall_timeout | 18.146 | 18.409 | ESCAPE 后 L2 VP-stall，绕不出去 |
| S2 | LOW_FORCE | 18.187 | 18.440 | 地图/候选塌缩，未进入有效 ESCAPE |

trap 不是主对比，但两套都失败，说明统一 A3D-E 在 trap 上不稳；S15 的失败
不是位姿（A3D−真值 0.265），而是逃逸策略/虚拟点。

---

## 3. 解释

1. **同一 A3D-E 下，差异只能来自 localmap/odometry**：
   concave S15 2/3 vs S2 0/3，平地两者都好；这与"FAST-LIO 在坡面退化、
   M2 被污染"的既有结论一致。
2. **S2 的失败不是 A3D-E 不会逃逸**：escape.csv 里 S2 有 2285 个 ESCAPE tick、
   多次 L2 VP-stall/restart，最终 ABORT；A3D−真值仍只有 0.4–0.5 m，
   说明位姿/图在脊脚已经不可用。
3. **1 m 到达 + 1 m GNSS 很紧**：S15 s1 规划 0.886 m、真值 1.013 m，
   严格口径失败；这不是算法没到，而是真值口径的边界。报告必须同时给
   `planner_arrived` 与 `truth_arrived`。
4. **S15 的 s3 失败**：ABORT 4 次 restart 耗尽；A3D−真值 0.278 m，
   位姿没问题，是逃逸策略在另一侧陷阱耗尽。需要 Stage 3 定位是
   goal-side/close-goal 还是 restart 预算。
5. **S2 的平地也不差**：obst_field 3/3；slalom/course 各有 1 次停住，
   与 FAST-LIO 平面退化的已知边界一致。

---

## 4. 实际踩到的问题

| # | 问题 | 现象 | 处理 |
| ---: | --- | --- | --- |
| 1 | V2 M2 冻结后 A3D 停摆 | trap S2 在 48 s 后无 CSV；M2 `frozen` 且 M1 停止时 `surface_builder` 提前 return | 修 `surface_builder.tick`：M1 stale 时继续重发缓存 M2；A3D 不再超时 |
| 2 | V2 脊脚 ABORT | concave S2 0/3，10–14 m | 已知 LIO/M2 退化；P2 的动机 |
| 3 | S15 trap 失败 | ESCAPE L2 VP-stall，18 m | 统一 A3D-E 在 trap 不稳；需单独调 goal-side/restart |
| 4 | 1 m 真值边界 | S15 s1 1.013 m | 分开报 planner/truth；不擅自放宽 |
| 5 | V2 slalom/course 停住 | 3.34 m / 8.4 m | FAST-LIO 平地/坡面退化；记录 |
| 6 | 两套 A3D-E 参数曾不一致 | — | 已统一为一份 yaml；source 只留 map/odom 配置 |

---

## 5. 局限

- n=3（concave）/2（平地），只能看趋势，不做显著性。
- V1.5 不消费 GNSS；S15 的 1 m GNSS 不影响它，S2 受影响——这是里程计差异，
  不能全归因于 localmap。
- scan 统一关闭；V1.5 历史成功用过 360° scan，S15 可能因此吃亏。
- 未跑 Stage 3（`S15_truth`、`S2_lio_only`）；无法把 S15 的 odom 误差与
  localmap 误差完全分开。
- trap 的 S2 结果是修复前/后各一次，均失败；未做 S15 scan-on 对照。

---

## 6. 下一步

1. **先修 S15 s3 / trap 的逃逸耗尽**：把 `max_escape_resets`/`fail_max`
   作为统一参数做 Stage 0 复测；不要只给 S15 开小灶。
2. **Stage 3 归因**：
   - `S15_truth`（`/odom_true`）→ odom 误差贡献；
   - `S2_lio_only`（不用 ENU）→ ENU/GNSS 贡献；
   - `S15_scan_on` → scan 贡献。
3. **P2**：S2 的 concave 失败与既有结论一致；优先做 M1 + V1.5 位姿的 `M2_fb`，
   再做 2 km 现场。
4. **报告口径**：主表同时列 planner/truth；concave 的 1.013 m 要标注"差 1.3 cm"。
