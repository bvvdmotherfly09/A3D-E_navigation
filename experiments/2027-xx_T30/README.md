# T-30 D1 批次记录（2026-12-13，kinematic 代理基座版）

> **重要限制**：本批数据在**运动学代理基座**上采集（本机 DART 6.12 缺 contact-surface
> feature，真实履带牵引恒为 0，官方 demo 同样不动）。本批只作"规划器机制"证据，
> 不得用于越障/爬坡/真实平台性能表述。详见
> `专家板/实验计划/T-30_D1重跑记录_20261213.md`。

## 运行矩阵

- 世界：`maze.sdf`、`maze_pillars.sdf`（Rubicon 在本机无法提供牵引，暂不可用）
- 配对：每世界 5 对（`code/d1_pairs.json`，maze_pillars 复用 maze 坐标）
- 种子：每对 2 个（沿起点→目标方向前移 0.25 m）
- 臂：S（`map_enabled:=false, use_map_for_a3d:=false`，原始点云）/ M（`map_enabled:=true, publish_local_map:=true, use_map_for_a3d:=true`）
- 节点：`a3d_node`，`escape_enabled:=false`，`failure_watchdog:=false`（两臂同预算 120 s）
- 基座：`ignition-gazebo-velocity-control-system`（运动学），spawn 朝北、spawn_z=0.10
- 传感器：Livox 模拟 32 线（64 线会让近距自车点淹没 local map，已回退）
- 并发：2 路隔离（独立 `IGN_PARTITION`/`ROS_DOMAIN_ID`）
- 合计：2 世界 × 2 臂 × 5 对 × 2 种子 = **40 回合**

## 结果（40/40 有效：A3D ready、无异常、帧数 ≥5）

| 世界 | 臂 | n | SR | 平均终点距离 | LF 占比 |
|---|---|---|---|---|---|
| maze | S | 10 | 0 | 9.74 m | 0.210 |
| maze | M | 10 | 0 | 12.14 m | 0.000 |
| maze_pillars | S | 10 | 2 | 5.72 m | 0.420 |
| maze_pillars | M | 10 | 0 | 12.14 m | 0.000 |

- **M 臂不可解释**：M 的内部 local map 仅 ~1.5k 点（S 原始点云 ~8k），有效 cell 常为 0，机器人全程不动。
  原因是 M 依赖"运动积累地图"，而运动又依赖地图给出可通行方向 → 在代理基座上形成鸡生蛋死锁。
- 因此 **本批不能用于 R1/R14 判定**；S 臂结果仅说明 A3D 基线在本环境多为直接失败（仅 maze_pillars 的 P2 两种子到达）。

## 关键排查（简）

1. 履带不动根因：本机 DART 6.12.1 缺 `ContactSurface`，TrackedVehicle/TrackController 无牵引力（官方 demo 复现）。
2. 真实履带不可用 → 运动学代理基座（VelocityControl）。
3. 高度图/mesh 地形在地面接触下无牵引（轮式/履带都空转），暂改用 box 世界。
4. Rubicon/开阔地形 local map 过稀（32 线只有少数射线落地）；64 线更糟（自车点淹没）→ 回退 32。
5. spawn 高度：VelocityControl 冻结竖直速度，必须按真实离地高度 spawn（0.10 m）。

## 复现

```bash
bash code/d1_run.sh maze S 2 1 /tmp/out        # 单格
python3 code/d1_batch2.py                      # 40 格
python3 code/d1_stats2.py                      # 统计（含抖动）
```

## 文件

- `d1_results_kin_v5.csv`：40 行原始结果
- `d1_stats_kin_v5.txt`：有效性 + 分臂统计 + 配对差
- `code/`：本批全部脚本（含诊断与 patch）
