# T-30 D1 批次记录（2026-12-12）

## 目的

D1：单帧（S）vs 有界记忆（M）两臂的 A/B 对照，为 K12"记忆减少判决空窗"与 R1/R14 判定提供同种子配对数据。

## 运行矩阵

- 世界：`maze.sdf`、`rubicon.sdf`
- 配对：每世界 5 对（起点—目标，见 `code/d1_pairs.json`）
- 种子：每对 2 个（初始位姿沿朝向前移 0.25 m）
- 臂：S（`map_enabled:=false, use_map_for_a3d:=false`，单帧原始点云）/ M（`map_enabled:=true, publish_local_map:=true, use_map_for_a3d:=true`）
- 参数：`a3d_node`，`escape_enabled:=false`，`v_max=0.28 m/s`，`control_rate_hz=16`，`goal_tolerance=0.5 m`，`T_max≈75 s`（脚本墙钟）
- 并发：2 路隔离（每格独立 `IGN_PARTITION` 与 `ROS_DOMAIN_ID`）
- 合计：2×2×5×2 = **40 回合**

## 有效性门槛

帧数 <20 的回合判无效（`code/d1_stats.py` 内置）：

- 无效 **22/40**：rubicon **19/20**（机器人未运动，见"问题"）、maze 3 格（11–13 帧，早停）。

## 有效数据统计（maze，n 小，仅初步）

| 臂 | n | 成功 | SR | 平均终点距离 | LOW_FORCE 占比 |
|---|---|---|---|---|---|
| 单帧 S | 8 | 4 | 50.0% | 3.39 m | 0.201 |
| 记忆 M | 9 | 5 | 55.6% | 2.38 m | 0.005 |

配对（7 对）：S 独赢 1、M 独赢 0、双赢 3；平均 (S−M) 终点距离差 0.40 m。

**结论状态：不能判 R1/R14**——rubicon 数据整体无效、抖动指标未计算、配对样本不足。待 rubicon 运动链路修复后重跑 22 格再判。

## 问题（Rubicon 全批无效）

1. **spawn_z 语义 bug（已修）**：`rubicon_terrain.py` 的 `slope_start` 是**坡度角（度）**，被误当高程写入 `spawn_z=6.2`。已改用 heightmap 反算 `start_z`（`code/rubicon_spawn_z.py`），并写入 `d1_pairs.json`。
2. **机器人不动（未解决）**：a3d_node 在 rubicon 中按帧输出 `v=0, w=±0.6`（纯原地转向），10 s 无位移触发 `stuck 0.00m` 看门狗。手动 `/cmd_vel` 能让 `odom` 变化，但 `ign model --pose` 显示**模型位姿不变**（轮子空转、基座不动）；疑似车体/履带与地形接触异常（spawn 高度或地形碰撞面）。
3. 诊断工具见 `code/`：`diag2_rubicon.sh`（TF/odom）、`diag3_rubicon.sh`（角速度）、`diag4_rubicon.sh`（加大净空）、`patch_node_debug.py`（env 门控调试打印，`A3D_DEBUG_MOTION=1` 生效；`revert_node_debug.py` 可回退）。

## 复现

```bash
# 单格
bash code/d1_run.sh rubicon S 1 1 /tmp/out_rub_S_p1_s1
# 全批（40 格，2 并发）
python3 code/d1_batch2.py
# 统计 + 有效性过滤
python3 code/d1_stats.py
```

## 数据文件

- `d1_results.csv`：40 行原始结果（无过滤）
- `d1_stats_20261212.txt`：有效性 + 分臂统计 + 配对差输出
