# T-30 D1 批次记录（2026-12-13，v8 真履带终版）

> **40/40 回合有效，真履带（DART 6.13）完成**；原预注册矩阵 maze + Rubicon。
> R14 灰区触发 → 记忆部分保留（第 6 章机制，不作独立创新点）。
> 系统改动与回滚见 `专家板/变更记录/20261213_DART6.13_真履带恢复.md`。

## 运行矩阵

- 世界：`maze.sdf` + `rubicon.sdf`（mesh 地形）
- 配对：每世界 5 对 × 2 种子；臂：S（单帧）/ M（V1.5 有界记忆 + 地面带滤波）
- 节点：`a3d_node`，`escape_enabled:=false`，`failure_watchdog:=false`，两臂同预算 120 s
- Rubicon 参数：`r_pitch_down_deg=25`、`r_roll_deg=18`（两臂相同）
- 基座：**真履带**（DART 6.13.2 + gz-physics5 重编；履带 link 坐标系翻转修正方向）
- 传感器：Livox 64 线 + `livox_clean min_range=0.6`

## 结果（40/40 有效）

| 世界 | 臂 | n | SR | 平均终点距离 | 抖动 |
|---|---|---|---|---|---|
| maze | S | 10 | 20% | 6.16 m | 0.182 |
| maze | M | 10 | 20% | 8.12 m | 0.260 |
| rubicon | S | 10 | **40%** | 4.36 m | 0.448 |
| rubicon | M | 10 | 0% | 9.05 m | 0.032 |

pooled：S 30%、M 10%，SR 差 20.0 pp。

## R1/R14

- R1：SR 差 20.0 pp（<25 ✓）、抖动比 2.16×（>2 ✗）→ R1 未严格触发。
- **R14 灰区（20–30 pp）触发** → 记忆部分保留；混杂：M 臂 Rubicon 地图稀疏（cells 2–6 vs S 22–31），不写"记忆有害"。

## 文件

- `d1_results_realtrack_v8.csv`、`d1_stats_realtrack_v8.txt`
- `T30_record.md`（完整：根因/真履带恢复/偏离/结果/判定）
- `code/`：脚本与补丁

## 复现（需 DART 6.13 + 重编 gz-physics5）

```bash
bash code/d1_run.sh maze S 2 1 /tmp/out
python3 code/d1_batch2.py      # 世界列表按需改
python3 code/d1_stats2.py
```
