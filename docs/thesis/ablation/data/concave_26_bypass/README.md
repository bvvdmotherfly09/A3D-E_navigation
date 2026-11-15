# concave_26_bypass：真值 + 20/12/10 稳定域 + 后半球虚拟目标

> 本轮（2026-11-15）：真值里程计 + 实车稳定域 + spawn 修正 + A3D-E 后半球偏置，
> 并保存论文支撑图。**结论：A3D-E 能到凹口并触发逃逸，但后半球候选在 6 m 场内
> 几乎全为 0，虚拟目标只能选到前向扇区，仍未绕出脊线。**

## 0. 一个重要修复：A3D-E 之前没有加载 A3D 参数

`a3d_params.yaml` 的顶层节点名原来是 `a3d_node:`，而 A3D-E 节点叫 `a3d_e_node`。
ROS 2 按节点名匹配参数段，因此**此前所有 A3D-E 实验都退回代码默认值
10°/5°/5°、flatness 0.93**，并不是配置里的 20/12/10。
现已改为通配 `/**`，A3D 与 A3D-E 共用同一套参数；本目录的 A3D-E 数据是修复后
（`params.json` 中 `r_pitch_up_deg=20.0`、`flatness=0.92`）的结果。

## 1. 运行配置

| 项 | 值 |
| --- | --- |
| 世界 / 目标 | `a3d_concave.sdf`，goal (26, 0) |
| 出生 | `spawn_z=2.75`（2.5 会埋履带约 5 cm） |
| 里程计 | `odom_topic:=/odom_true`、`use_odom_twist:=false` |
| 稳定域 | `r_pitch_up=20°`、`r_pitch_down=12°`、`r_roll=10°`、`flatness=0.92` |
| A3D | N=24、r_max=6 m、sigmoid λ、20 Hz、direct V、v_max=0.28 |
| A3D-E | `w_rear=2.5`、D4 `h<0.15 & v_R<0.50` 持续 2 s、`detect_grace=60 s`、D3 需 15 s 无距离刷新 |

## 2. 结果

| | A3D | A3D-E |
| --- | ---: | ---: |
| 最大 x | **11.67 m** | **11.29 m** |
| 最近目标距离 | **14.34 m** @78.0 s | **14.71 m** @69.7 s |
| 触发 | — | D4 @凹口，虚拟 sector 12（180°） |
| 状态 | **FAILED**（23 次航向翻转/10 s） | **ABORT**（120 s 逃逸超时） |
| 终点 | (10.24, …)，15.80 m | (5.73, …)，20.27 m |

- A3D 到凹口 x≈11.7 m 后震荡、看门狗判 FAILED；
- A3D-E 这次也到了 x≈11.3 m，D4 在凹口触发，初始虚拟扇区 12=180°（后向），
  但后续重规划在 6 m 场里找不到后向自由扇区，只能选前向（快照 76.3 s 时 sector 1=15°），
  机器人退到 x≈5.7 m 后超时 ABORT。

## 3. 为什么后半球偏置没生效

![virtual target](../../figures/bypass/virtual_target_a3de.png)

76.3 s 的极坐标（图中的 h_i 柱）显示：**后向 ±45° 的 h 几乎都为 0**，只有前向
15°–45° 有 0.5–0.6 的自由度。原因是 A3D-E 的虚拟目标只在 **6 m A3D 场**里选扇区，
而机器人自身/凹腔侧壁遮住了近后向；15 m SSLAM 里虽然有退路，但没有参与虚拟目标选择。
所以后向项再大，也选不到“后向可通行”的扇区，只能被前向自由空间拉回墙边。

## 4. 论文支撑图（`docs/thesis/ablation/figures/bypass/`）

| 图 | 文件 |
| --- | --- |
| TFSH / TFSF 热力图 + 极坐标（A3D，70.6 s，x=10.55） | `tfsf_a3d.png` |
| TFSH / TFSF 热力图 + 极坐标（A3D-E，76.3 s，ESCAPE） | `tfsf_a3de.png` |
| SSLAM 单帧 vs 融合点云（A3D） | `slam_a3d.png` |
| SSLAM 单帧 vs 融合点云（A3D-E） | `slam_a3de.png` |
| CELL 吸引力 λ·TI（A3D） | `cell_a3d.png` |
| CELL 吸引力 λ·TI（A3D-E） | `cell_a3de.png` |
| 虚拟目标极坐标（h_i、真实目标、虚拟扇区、选中 path） | `virtual_target_a3de.png` |
| 3D 路径（真值） | `path3d_a3d.png`、`path3d_a3de.png` |

![a3de path](../../figures/bypass/path3d_a3de.png)

生成脚本：`docs/thesis/ablation/make_bypass_vis.py`；TFSH 图由
`ros2 run a3d_nav plot_a3d_debug --which tfsf` 生成。

## 5. 下一步：用 15 m SSLAM 选绕行 waypoint

后半球偏置本身是对的，但输入（6 m h 场）里没有后向自由空间。下一步应：

1. 在 **15 m SSLAM 高程图**上找自由、坡度在 20/12/10 内的绕行 **waypoint**
   （例如脊线侧后方 y≈±8 m、x≈14–16 m）；
2. 用 waypoint 的方位改写虚拟扇区，仍由 6 m `path[SVD][CELL]` 跟踪；
3. 到 waypoint 或真实目标扇区恢复自由后退出 ESCAPE。

这正是“大范围 SSLAM + 小范围 path[SVD][CELL]”的两层结构；只改 6 m 场的权重
无法让机器人绕出 12 m 宽的脊线。

## 6. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_bypass/debug/a3d \
  dump_every:=600 dump_max:=4 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_bypass/a3d.csv

ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_concave.sdf goal_x:=26 goal_y:=0 spawn_z:=2.75 \
  drive_mode:=angle control_mode:=direct startup_spin:=false \
  odom_topic:=/odom_true use_odom_twist:=false escape_selector:=sa \
  debug_dir:=$PWD/docs/thesis/ablation/data/concave_26_bypass/debug/a3de \
  dump_every:=200 dump_max:=12 \
  log_csv:=$PWD/docs/thesis/ablation/data/concave_26_bypass/a3de.csv

ros2 run a3d_nav plot_a3d_debug \
  --snapshot .../debug/a3de/snapshot_03.pkl \
  --out-prefix docs/thesis/ablation/figures/bypass/tfsf_a3de --which tfsf
MPLCONFIGDIR=$PWD/.mplconfig python3 docs/thesis/ablation/make_bypass_vis.py
```
