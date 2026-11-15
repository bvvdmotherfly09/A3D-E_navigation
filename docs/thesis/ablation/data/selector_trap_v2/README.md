# selector_trap_v2：E2 四组消融（当前 4362f3f 代码）

场景 `a3d_trap.sdf`（正对陡丘，goal 22,0，spawn 2.4），真值里程计、20/12/10。
四组：①A3D 原版；②A3D+贪心虚拟目标（扇区逃逸，rear_point=false）；
③A3D+随机逃逸；④A3D-E（rear_point=true、SA、V1.2 链 + D4/复位修复）。

| 组 | 路径 [m] | 终点误差 [m] | 状态 | 仿真时间 [s] |
| --- | ---: | ---: | --- | ---: |
| ① A3D | 3.7 | 18.40 | FAILED | 273.9 |
| ② + greedy | 34.7 | 35.85 | STALLED | 388.6 |
| ③ + random | 29.6 | 20.81 | NAVIGATE（未到达） | 367.3 |
| **④ A3D-E** | **59.9** | **0.38** | **ARRIVED** | 576.0 |

A3D-E 只触发 1 次 ESCAPE（D3，扇区 15），链 4 点、相位 31.9°、目标扇区 free
后恢复，402.8 s 首次 ≤0.5 m，0.376 m 到达。②③ 的扇区逃逸都退到 20–36 m 外，
没有回到目标。

![comparison](../../figures/selector_trap_v2/comparison.png)

![a3de path](../../figures/selector_trap_v2/path3d_a3de.png)

支撑图：`figures/selector_trap_v2/`（comparison、path3d_*、tfsf_*、slam_*、
cell_*、virtual_a3de）。数据：`data/selector_trap_v2/`。
复现：`bash docs/thesis/ablation/run_trap4.sh`；出图：`make_trap4_vis.py`。
