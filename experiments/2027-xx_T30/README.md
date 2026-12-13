# T-30 D1 批次记录（2026-12-13，v9 真履带+真值判定终版）

> 40/40 有效；pooled SR：**S 40% / M 0%**（SR 差 40 pp）。R1 与 R14 灰区均不触发；
> M 臂地图稀疏混杂已报告，**不写"记忆有害"**。v8 数据作废（履带 `/odom` 漂移可达 16 m）。
> 评估按 HOSTCOMPUTER 分支（`4320238`）设置：`steering_efficiency=1.0`、`/odom_true` 真值、
> 规划位姿用 spawn 系真值 `/odom_rel`、成功率按真值 ≤0.5 m。

## 运行矩阵

- 世界：`maze.sdf` + `rubicon.sdf`（mesh 地形）
- 配对：每世界 5 对 × 2 种子；臂：S（单帧）/ M（V1.5 有界记忆 + 地面带滤波）
- 节点：`a3d_node`，`escape_enabled:=false`，`failure_watchdog:=false`，两臂同预算 120 s
- Rubicon 参数：`r_pitch_down_deg=25`、`r_roll_deg=18`（两臂相同）
- 基座：**真履带**（DART 6.13.2 + gz-physics5 重编；履带 link 坐标系翻转修正方向）
- 传感器：Livox 64 线 + `livox_clean min_range=0.6`
- 评估：真值位姿/真值到达（`/odom_true`）

## 结果（40/40 有效）

| 世界 | 臂 | n | SR | 平均终点距离（真值） | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | **40%** | 4.62 m | 0.129 |
| maze | M | 10 | 0% | 7.99 m | 0.264 |
| rubicon | S | 10 | **40%** | 6.11 m | 0.348 |
| rubicon | M | 10 | 0% | 8.98 m | 0.043 |

pooled：S 40%、M 0%，SR 差 40.0 pp。

## 规则判定

- R1 需"SR 差 <25 pp **且** 抖动差 <2×"：SR 差 40 pp → **R1 未触发**。
- R14 灰区仅覆盖 20–30 pp：40 pp **不落灰区** → **R14 不触发**。
- 混杂：M 臂有效 cell 仅 2–6/144（S 12–27）、耗时更高、Rubicon 地图 1.5–9 k 点 →
  **不把"S 优于 M"归因于记忆有害**；记忆仍只作第 6 章机制，不主张独立贡献。

## 文件

- `d1_results_truth_v9.csv`、`d1_stats_truth_v9.txt`
- `T30_record.md`（完整记录：真履带恢复、真值化、偏离、结果、判定）
- `code/`：D1 脚本 + `odom_relay.py` + `read_odom_true.py`

## 复现

```bash
bash code/d1_run.sh maze S 2 1 /tmp/out
python3 code/d1_batch2.py
python3 code/d1_stats2.py
```
