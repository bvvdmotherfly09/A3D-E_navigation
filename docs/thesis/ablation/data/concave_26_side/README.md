# concave_26_side：侧向选择 + 切向取点 + 目标扇区自由退出（最终成功）

> 按 2→1 顺序完成：
> **2** 链退出条件 = 相位 ≥30° **且 当前真实目标扇区 ±1 的 h > h_free**；
> **1** 首点前比较 GA 两侧 4–12 m 内的可通行点数，**选更开阔的一侧**；
> 取点仍用切向评分（`|d·t̂|/|d|`）。
>
> 结果：D4 后在右侧链 **2 个点** 到相位 **56.8°**，目标扇区打开后恢复原目标，
> **0.361 m 到达（ARRIVED）**。

## 1. 结果

| | 值 |
| --- | ---: |
| 链点 | (8.85, −10.95) → (13.95, −19.65) |
| 链终止 | 相位 **56.8° ≥30° 且目标扇区 free** |
| 路径长度 | **57.5 m** |
| 首次 ≤0.5 m | **344.7 s**（25.75, −0.43，0.499 m） |
| 终点 | (25.82, −0.31)，**0.361 m** |
| 状态 | **ARRIVED**（max x 25.82，min y −19.07） |

![phase](../../figures/side/phase_a3de.png)

![path](../../figures/side/path3d_a3de.png)

| 支撑图（`figures/side/`） | 文件 |
| --- | --- |
| A3D 凹口 TFSH / SSLAM / CELL | `tfsf_a3d.png`、`slam_a3d.png`、`cell_a3d.png` |
| A3D-E 逃逸 TFSH / SSLAM / CELL | `tfsf_a3de.png`、`slam_a3de.png`、`cell_a3de.png` |
| A3D-E 虚拟点极坐标 | `virtual_point_a3de.png` |
| 3D 路径（含 2 个链点） | `path3d_a3de.png` |

## 2. 四组对比（同 20/12/10、真值里程计、距离窗口、spawn 2.75）

| 方案 | 链点 | 终止相位 | 路径 | 结果 |
| --- | ---: | ---: | ---: | --- |
| 非切向 30°（chain30） | 8 | 30.9° | 70.3 m | 0.353 ARRIVED（右侧） |
| 切向 30°（tangent） | 2 | 38.6° | 55.7 m | 16.23 STALLED（随机左侧） |
| 切向 + 仅目标扇区自由（goalexit） | 1（后无候选） | — | — | ABORT（脊线近角） |
| **切向 + 侧向选择 + 目标扇区自由（side）** | **2** | **56.8°** | **57.5 m** | **0.361 ARRIVED** |

结论：
- 切向取点把链从 8 点压到 2 点，路径 70.3→57.5 m；
- 仅加“目标扇区自由”会在脊线近角找不到同侧下一点而 ABORT，所以必须先做侧向选择；
- 侧向选择让首点落到外侧（(8.85,−10.95)），链沿切向继续到 (13.95,−19.65)，
  目标扇区打开后才退出，随后 A3D 从右端绕过并到达。

## 3. 实现要点

- `goal_sector_free()` 用**当前** `goal_bearing` 计算目标扇区（±1），
  修复了原来固定 `real_goal_sector` 在转向后失效的问题；
- 首点的侧向分数：GA 两侧 4–12 m 内可通行点数，取较多的一侧；
- 链上候选：同侧、相位进展 ≥2°、`score=|d·t̂|/|d|` 最高（前 3 名随机）；
- `phase_stop_deg=30`、`chain_step_deg=2`、`chain_max_points=20`、`max_escape_time=300 s`。

## 4. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_side/debug/a3de \
  dump_every:=200 dump_max:=20 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_side/a3de.csv
```
