# T-30 D1 批次记录（2026-12-13，v6 最终版）

> 40/40 回合有效；S/M 两臂均可运行；**R14 灰区规则触发**（记忆部分保留）。
> 平台限制：本机 DART 6.12 无履带牵引，D1 在**运动学代理基座**上完成；Rubicon 不可用，
> 世界集为 maze + maze_pillars。本批只作"规划器机制"证据，不作越障/真实平台表述。

## 运行矩阵

- 世界：`maze.sdf`、`maze_pillars.sdf`
- 配对：每世界 5 对 × 2 种子；臂：S（单帧）/ M（V1.5 有界记忆 + 地面带滤波）
- 节点：`a3d_node`，`escape_enabled:=false`，`failure_watchdog:=false`，两臂同预算 120 s
- 基座：VelocityControl 运动学；spawn 朝北、z=0.10；目标为 odom 相对量
- 传感器：Livox 64 线 + `livox_clean min_range=0.6`
- 并发 2 路隔离（独立 IGN_PARTITION / ROS_DOMAIN_ID）

## 结果

| 世界 | 臂 | n | SR | 平均终点距离 | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | 20% | 7.56 m | 0.440 |
| maze | M | 10 | 0% | 11.15 m | 0.021 |
| maze_pillars | S | 10 | 20% | 5.14 m | 0.293 |
| maze_pillars | M | 10 | 0% | 10.81 m | 0.096 |

配对：maze 距离差 S−M = −3.59 m（S 独赢 2、M 独赢 0）；pillars −5.67 m。

## R1/R14

- R1：SR 差 20.0 pp（<25 ✓），抖动比 20.95×（>2 ✗）→ R1 未严格触发。
- **R14 灰区**（20–30 pp）触发 → 记忆部分保留：写入第 6 章、不作独立创新点；报告灰区事实；
  因 M 臂地图稀疏/中途停滞（cells 3–11 vs S 15–25、耗时 25–30 ms vs 12–13 ms），**不写"记忆有害"**。

## 文件

- `d1_results_kin_v6.csv`、`d1_stats_kin_v6.txt`
- `T30_record.md`（完整记录：根因、代理、偏离、混杂、判定）
- `code/`：全部脚本与补丁

## 复现

```bash
bash code/d1_run.sh maze S 2 1 /tmp/out
python3 code/d1_batch2.py
python3 code/d1_stats2.py
```
