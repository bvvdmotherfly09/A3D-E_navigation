# T-30 D1 批次记录（2026-12-13，v7 原矩阵版）

> 40/40 回合有效，**原预注册矩阵 maze + Rubicon 已跑通**；R14 灰区规则触发（记忆部分保留）。
> 平台限制：本机 DART 6.12 无履带牵引，D1 在**运动学代理基座**上完成；Rubicon 用 mesh 世界 +
> 放宽坡度门限（`r_pitch_down_deg=25, r_roll_deg=18`，两臂同参数）跑通，机器人可位移、A3D 可规划。
> 本批只作"规划器机制"证据，不作越障/真实平台性能表述。

## 运行矩阵

- 世界：`maze.sdf`（v6 结果）+ `rubicon.sdf`（v7 新跑）
- 配对：每世界 5 对 × 2 种子；臂：S（单帧）/ M（V1.5 有界记忆 + 地面带滤波）
- 节点：`a3d_node`，`escape_enabled:=false`，`failure_watchdog:=false`，两臂同预算 120 s
- Rubicon 参数：`r_pitch_down_deg=25`、`r_roll_deg=18`（两臂相同）
- 基座：VelocityControl 运动学；spawn 朝北、z=start_z+0.35（Rubicon）/0.10（maze）
- 传感器：Livox 64 线 + `livox_clean min_range=0.6`；M 臂 `source_v15` 地面带滤波

## 结果（v7，40/40 有效）

| 世界 | 臂 | n | SR | 平均终点距离 | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | **20%** | 7.56 m | 0.440 |
| maze | M | 10 | 0% | 11.15 m | 0.021 |
| rubicon | S | 10 | 0% | 8.30 m | 0.421 |
| rubicon | M | 10 | 0% | 9.18 m | 0.002 |

配对：maze S−M 终点距离差 −3.59 m（S 独赢 2、M 独赢 0）；rubicon −0.88 m（双方 0 胜）。

## R1/R14

- R1：SR 差（maze）= 20.0 pp（<25 ✓），抖动比 = 20.95×（>2 ✗）→ R1 未严格触发。
- **R14 灰区（20–30 pp）触发** → 记忆部分保留：写入第 6 章、不作独立创新点；报告灰区事实；
  因 M 臂地图仍偏稀（cells 1–11 vs S 15–36）、耗时更高，**不写"记忆有害"**，也不给记忆加分。

## 关键修复回顾

1. DART 6.12 缺 contact-surface → 履带无牵引（官方 demo 复现）；用 VelocityControl 运动学代理绕过。
2. M 臂 LocalMap "最新观测覆盖" 导致墙/地混存 → 地面带滤波（z∈[-0.80,0.10]）后才形成可用 2.5D 面。
3. Rubicon：mesh 地形 + 64 线 + 0.6 m 清洗半径 + 放宽坡度门限后，A3D 可形成 35+/144 有效 cell、机器人可位移。

## 文件

- `d1_results_orig_v7.csv`：40 行（maze 20 + rubicon 20）
- `d1_results_rubicon_v7.csv`、`d1_stats_orig_v7.txt`
- `T30_record.md`：完整记录（根因/代理/偏离/混杂/判定）
- `code/`：全部脚本与补丁

## 复现

```bash
bash code/d1_run.sh maze S 2 1 /tmp/out
bash code/d1_run.sh rubicon S 1 1 /tmp/out2
python3 code/d1_batch2.py      # 世界列表按需改
python3 code/d1_stats_combined.py
```
