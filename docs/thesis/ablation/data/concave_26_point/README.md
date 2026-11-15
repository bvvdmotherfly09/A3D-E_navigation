# concave_26_point：随机后向两侧虚拟点 + SSLAM 距离窗口

> 本轮（2026-11-15）按设计实现两件事：
> 1. A3D-E 的虚拟目标改为**在 SSLAM 上随机采样的后向两侧点**，开到点后**恢复原目标**导航；
> 2. SSLAM 保留窗口从“时间 40 s”改为“**里程计移动距离 10 m**”，静止时不再把旧图清空。
>
> 结果：机制按预期工作（5 次逃逸、到点后都恢复原目标），但随机点仍被限制在脊线近侧
> 的可通行区（|y|≲4.5 m），机器人没有完成绕行；这是可见性/地图覆盖问题，不是点机制问题。

## 1. 配置

| 项 | 值 |
| --- | --- |
| 世界 / 目标 | `a3d_concave.sdf`，goal (26, 0) |
| 出生 / 里程计 | `spawn_z=2.75`、`/odom_true`、`use_odom_twist:=false` |
| 稳定域 | 20° / 12° / ±10°，flatness 0.92 |
| SSLAM 窗口 | `map_window_mode=distance`、`map_window_dist=10.0 m` |
| 虚拟点 | `rear_point=true`、距离 2.5–12 m、机体后向两侧 100–170°/190–260°、侧向偏移 ≥3 m、`vp_arrive=0.8 m` |
| 逃逸检测 | D4 `h<0.15 & v_R<0.50` 2 s、D3 15 s 无 dist 刷新、`detect_grace=60 s` |

## 2. 结果

| | A3D | A3D-E |
| --- | ---: | ---: |
| 最近目标距离 | **14.45 m** @77.1 s | **14.52 m** @447.6 s |
| 最大 x | 11.55 m | 11.48 m |
| 状态 | **FAILED**（震荡 5 次/10 s） | 5 次 ESCAPE，全部“到点恢复原目标”，未 ABORT |
| 终点 | (11.49, 0.47)，14.52 m | (8.99, −0.75)，17.03 m |

A3D-E 的 5 个随机虚拟点（日志）：

| # | 虚拟点 (x, y) | 距离 | 结果 |
| ---: | --- | ---: | --- |
| 1 | (3.60, 4.05) | 8.58 m | 到达，恢复原目标 |
| 2 | (0.45, −1.50) | 10.97 m | 到达，恢复原目标 |
| 3 | (6.90, 3.15) | 5.43 m | 到达，恢复原目标 |
| 4 | (7.20, −4.05) | 5.95 m | 到达，恢复原目标 |
| 5 | (10.65, −4.50) | 4.61 m | 到达，恢复原目标 |

## 3. SSLAM 距离窗口的效果

- 旧 40 s 时间窗口在凹口把 map 从 12k 掉到 **1.4k**（`concave_26_true`）；
- 本轮 A3D 失败时 map **9998**，A3D-E 末尾约 **9860**，没有再出现“时间到、图被清空”；
- 静止/慢速时 `travel` 不增加，旧图保留；移动超过 10 m 才按距离淘汰，内存仍然有界。

## 4. 为什么还没绕出去

![virtual point](../../figures/point/virtual_point_a3de.png)

![a3de path](../../figures/point/path3d_a3de.png)

- 随机点虽然在“后向两侧”，但 15 m SSLAM 在凹口只看到脊线近侧的自由区；
  可通行点集中在 **|y| ≲ 4.5 m、x ≲ 11 m**，点（3.6,4.05）等都在脊线前面；
- 机器人到点后恢复原目标，A3D 又朝墙走，形成“墙—随机点—墙”的星形往返（3D 图）；
- 真正的绕行点应在脊线外侧（例如 x≈16–21、y≈±8–10），但那里在当前视角下被脊线遮挡，
  不在 SSLAM 的自由点集里。

**结论**：随机后向点 + 到点恢复的机制是对的；瓶颈是“点集里没有外侧绕行点”。
下一步要么让虚拟点在 SSLAM 边界/外推方向上采样（迫使机器人走到侧面看出去），
要么把单点改成“侧面 waypoint 链”，而不是每次回到原目标。

## 5. 论文支撑图（`docs/thesis/ablation/figures/point/`）

| 图 | 文件 |
| --- | --- |
| TFSH/TFSF 热力图 + 极坐标（A3D） | `tfsf_a3d.png` |
| TFSH/TFSF 热力图 + 极坐标（A3D-E，逃逸中） | `tfsf_a3de.png` |
| SSLAM 单帧 vs 融合点云 | `slam_a3d.png`、`slam_a3de.png` |
| CELL 吸引力 λ·TI | `cell_a3d.png`、`cell_a3de.png` |
| 随机虚拟点极坐标（h_i、点、真实目标、选中 path） | `virtual_point_a3de.png` |
| 3D 路径（真值） | `path3d_a3d.png`、`path3d_a3de.png` |

## 6. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_point/debug/a3de \
  dump_every:=200 dump_max:=12 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_point/a3de.csv

MPLCONFIGDIR=$PWD/.mplconfig python3 docs/thesis/ablation/make_point_vis.py
```
