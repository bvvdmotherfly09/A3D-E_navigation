# concave 内凹陷阱：A3D / A3D-E 单组对照

> 任务太多，先只跑 **concave_26** 一组。A3D 配置严格对齐 `7f0dfff`：
> N=24、r_max=6 m、sigmoid λ、flatness 0.93、DBSCAN、20 Hz、direct V、v_max=0.28。
> 仿真使用 `headless:=true`（server-only，无 Gazebo GUI）。

## 1. 地形

`a3d_concave.sdf` / `heightmap_concave.png`：粗糙基底 + U 形脊线（开口朝向出生点，
背墙 x=18，两侧 y=±5）；出生高度 2.5 m，目标 (26,0)/(32,0)。

![terrain](figures/terrain_concave.png)

## 2. 结果（concave_26）

| 指标 | A3D | A3D-E |
| --- | ---: | ---: |
| 路径长度 | 25.9 m | 25.81 m |
| 仿真时间 | 286.6 s | 391.9 s |
| 终点误差 | **0.52 m** | **0.55 m** |
| ≤0.5 m | 否（差 0.02 m） | 否（差 0.05 m） |
| ESCAPE / ABORT | — | **2358 / 1712 tick** |
| 控制/算法 | 20 Hz, 直接 V | 20 Hz, 直接 V |

两条路径几乎重合；A3D-E 实际触发了 ESCAPE（2358 tick）并最终进入 ABORT（1712 tick），
但终点仍接近 A3D。本组**不能证明逃逸增益**，只能作为 A3D-E 状态机和
“不破坏基线”的对照；A3D-E 更慢且中段反复 STALLED。

## 3. 可视化

### 路径 3D

| A3D | A3D-E |
| --- | --- |
| ![a3d 3d](figures/path3d_concave_26_a3d.png) | ![a3de 3d](figures/path3d_concave_26_a3de.png) |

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
├── escape.csv                 # A3D-E 状态（ESCAPE 2358, ABORT 1712 tick）
└── debug/a3d,snapshot_00..03.pkl
    debug/a3de,snapshot_00..03.pkl
```

- `a3d.csv` 5258 行、`a3de.csv` 7575 行；A3D-E `escape.csv` 中
  `ESCAPE=2358`、`ABORT=1712` tick；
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
