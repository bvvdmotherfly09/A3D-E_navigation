# concave 内凹陷阱：A3D / A3D-E 单组对照

> **⚠️ 本页数据作废（2026-11-15 复核）**：`spawn_z=2.5` 会把履带埋入地形约 5 cm，
> 机器人物理上停在出生点；Gazebo `TrackedVehicle` 的 `/odom` 仍按指令积到 25.9 m，
> 3D 图上的“翻脊线”是指令里程漂移的产物，不是真实轨迹。真值 `/odom_true` 重跑见
> **[data/concave_26_true/README.md](data/concave_26_true/README.md)**（A3D 最远 x=10.52 m）；
> 20/12/10 稳定域 + 后半球逃逸见
> **[data/concave_26_bypass/README.md](data/concave_26_bypass/README.md)**；
> 随机后向两侧点 + 距离窗口 SSLAM 见
> **[data/concave_26_point/README.md](data/concave_26_point/README.md)**；
> 30° 相位链成功绕过并到达见
> **[data/concave_26_chain30/README.md](data/concave_26_chain30/README.md)**；
> 切向 + 侧向选择 + 目标扇区自由的最终成功见
> **[data/concave_26_side/README.md](data/concave_26_side/README.md)**。

> 任务太多，先只跑 **concave_26** 一组。A3D 配置严格对齐 `7f0dfff`：
> N=24、r_max=6 m、sigmoid λ、flatness 0.93、DBSCAN、20 Hz、direct V、v_max=0.28。
> 仿真使用 `headless:=true`（server-only，无 Gazebo GUI）。

## 1. 地形

`a3d_concave.sdf` / `heightmap_concave.png`：粗糙基底 + **加高** U 形脊线（开口朝向出生点，
背墙 x=18 约 3.2 m，两侧 y=±5 约 2.4–2.6 m，height range 4 m）；出生高度 **2.75 m**（2.5 会埋履带约 5 cm），
目标 (26,0)/(32,0)。

![terrain](figures/terrain_concave.png)

## 2. 结果（concave_26）

| 指标 | A3D | A3D-E |
| --- | ---: | ---: |
| 路径长度 | 25.94 m | 25.93 m |
| 仿真时间 | 291.0 s | 286.6 s |
| 终点误差 | **0.53 m** | **0.69 m** |
| ≤0.5 m | 否 | 否 |
| 导航状态 | **FAILED @132.05 s** | **NAVIGATE → ABORT** |
| ESCAPE / ABORT | — | 2206 / 523 tick |

A3D 的看门狗在 132.05 s 判定 `stuck: 0.49m in 10s (dist=0.53m)`，进入
`FAILED` 并停车；A3D-E 关闭基线看门狗，触发 D4/D3 的 ESCAPE（2350 tick），
最终到 0.69 m。A3D-E 最终 ABORT，终点 0.69 m；本次没有绕过障碍。

## 3. 可视化

### 路径 3D

| A3D | A3D-E |
| --- | --- |
| ![a3d 3d](figures/path3d_concave_26_a3d.png) | ![a3de 3d](figures/path3d_concave_26_a3de.png) |

### 导航失效诊断（A3D）

![watchdog](figures/watchdog_concave_26_a3d.png)

### 轨迹 + 速度 + TFSH

| A3D | A3D-E |
| --- | --- |
| ![a3d traj](figures/trajectory_concave_26_a3d.png) | ![a3de traj](figures/trajectory_concave_26_a3de.png) |

### 中途极坐标 TFSF / λ

| A3D | A3D-E |
| --- | --- |
| ![a3d polar](figures/polar_concave_26_a3d.png) | ![a3de polar](figures/polar_concave_26_a3de.png) |

### 中途 CELL 吸引力

| A3D | A3D-E |
| --- | --- |
| ![a3d cell](figures/cell_concave_26_a3d.png) | ![a3de cell](figures/cell_concave_26_a3de.png) |

### 中途点云 SSLAM

| A3D | A3D-E |
| --- | --- |
| ![a3d slam](figures/slam_concave_26_a3d.png) | ![a3de slam](figures/slam_concave_26_a3de.png) |

## 4. 数据

```
data/concave_26/
├── a3d.csv / a3d.log
├── a3de.csv / a3de.log
├── escape.csv                 # A3D-E 状态（ESCAPE 2206, ABORT 523 tick）
└── debug/a3d,snapshot_00..03.pkl
    debug/a3de,snapshot_00..03.pkl
```

- `a3d.csv` 5480 行、`a3de.csv` 5367 行；A3D-E `escape.csv` 中
  `ESCAPE=2206`、`ABORT=523` tick；A3D `FAILED=3170` tick；
- 中途图取 `snapshot_01.pkl`；
- 3D 图由 `make_path3d.py` 生成；极坐标由 `plot_a3d_debug`；CELL/SLAM 由
  `make_concave_vis.py` 生成。

## 5. 复现

```bash
source install/setup.bash
python3 docs/thesis/ablation/run_ablation.py --only concave_26 --force
python3 docs/thesis/ablation/make_path3d.py
# 极坐标
ros2 run a3d_nav plot_a3d_debug \
  --snapshot docs/thesis/ablation/data/concave_26/debug/a3d/snapshot_01.pkl \
  --out-prefix docs/thesis/ablation/figures/polar_concave_26_a3d --which tfsf
# CELL/SLAM
python3 docs/thesis/ablation/make_concave_vis.py
```

## 6. 结论与下一步

- 该 concave U 形路径 A3D 本身可以通过，A3D-E 未触发，不能作为逃逸有效性实验；
- 下一组应选**更窄的 U 形开口/更高背墙**或把目标放在凹腔内部，使 A3D 真正进入
  D1/D4 局部极小，再比较 A3D-E 的 ESCAPE/路径长度；
- 本轮只保留 concave_26 数据；course/其他地形不再混入这组对照。
