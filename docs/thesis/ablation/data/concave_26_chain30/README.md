# concave_26_chain30：30° 相位链成功绕过凹形陷阱

> **本轮是第一次真正“从一旁绕过”：**
> A3D 在凹口 FAILED；A3D-E 的同侧 waypoint 链从右侧绕过脊线，
> 链到相位 **30.9° ≥ 30°** 后恢复原目标，最终 **0.353 m 到达（ARRIVED）**。
>
> 配置：`phase_stop_deg=30.0`、`chain_step_deg=2.0`、`chain_max_points=20`、
> `max_escape_time=300 s`；其余同 `concave_26_chain10`（真值里程计、
> `spawn_z=2.75`、20/12/10、距离窗口 10 m）。

## 1. 结果

| | A3D | A3D-E（chain30） |
| --- | ---: | ---: |
| 终点误差 | 14.45 m（FAILED） | **0.353 m（ARRIVED）** |
| 路径长度 | — | 70.3 m |
| 到达时间 | — | **415.0 s**（首次 ≤0.5 m） |
| 最大 x / \|y\| | 11.55 / 0.5 | 25.77 / **15.6** |
| 导航状态 | FAILED @77 s | **ARRIVED** |

- A3D 数据取自同一套 20/12/10 + 距离窗口 + 真值里程计的
  `concave_26_point/a3d.csv`（最近 14.45 m，FAILED）；
- A3D-E 从凹口 D4 触发，链沿**右侧**走到 y≈−16.2 m，相位 30.9° 后恢复目标，
  随后绕过脊线右端到达 (25.77, −0.27)。

## 2. 链上的 8 个点

| # | 虚拟点 (x, y) | 到点后的相位（相对 A，°） |
| ---: | --- | ---: |
| 1 | (5.55, −1.80) | ~2 |
| 2 | (6.60, −3.60) | ~5 |
| 3 | (2.55, −6.60) | ~10 |
| 4 | (5.70, −6.75) | ~13 |
| 5 | (6.75, −8.55) | ~17 |
| 6 | (6.60, −10.50) | ~21 |
| 7 | (0.00, −14.55) | ~28 |
| 8 | (−0.45, −16.20) | **30.9 → 恢复原目标** |

链期间 `phase` 从 180° 单调走到 210.9°（相对 A 的 30.9°），随后继续到 ~240°
绕过脊线右端；到点恢复后 A3D 直接到达目标。

![phase](../../figures/chain30/phase_a3de.png)

![path](../../figures/chain30/path3d_a3de.png)

## 3. 与 2°/10° 的对比

| 阈值 | 结果 |
| ---: | --- |
| 2° | 一到点即恢复（相位 3.7–4.6°），仍回到同一 trap（`concave_26_chain`） |
| 10° | 3 点链到 13.2° 后恢复，仍在 x≈11.4 m 再次 D4（`concave_26_chain10`） |
| **30°** | **8 点链到 30.9°，绕过脊线右端，0.353 m 到达** |

结论：30° 覆盖了脊线右端的绕行相位（约 27–30°），是当前场景的有效阈值；
阈值必须与障碍的角宽度匹配，而不是一个任意小量。

## 4. 论文支撑图

| 图 | 文件 |
| --- | --- |
| 相位-时间（含 30° 阈值与链区间） | `figures/chain30/phase_a3de.png` |
| 3D 路径 + 8 个链点 | `figures/chain30/path3d_a3de.png` |
| A3D 凹口 TFSH / SSLAM / CELL（同参数基线） | `figures/point/tfsf_a3d.png` 等 |
| A3D-E 逃逸 TFSH / SSLAM / 虚拟点极坐标 | `figures/point/tfsf_a3de.png`、`slam_a3de.png`、`virtual_point_a3de.png` |

## 5. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_chain30/debug/a3de \
  dump_every:=200 dump_max:=20 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_chain30/a3de.csv
```

> 运行约 450 s 仿真时间；`max_escape_time=300 s` 足够覆盖 8 点链（约 240 s）。
