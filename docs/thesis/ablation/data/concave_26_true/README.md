# concave_26_true：真值里程计下的 A3D / A3D-E 复核

> 目的：验证 `concave_26` 里“3D 路径翻越 4 m 脊线”的现象是不是里程计造成的。
> 结论：**是。** 用 Gazebo 模型真值 `/odom_true` 重跑后，A3D 最远只到 **x=10.52 m**
>（脊线在 x=16 m），不再出现穿越；A3D 在凹口前震荡并被判 FAILED。
>
> 复现参数：`spawn_z=2.75`（原 2.5 会把履带埋入地形约 5 cm）、
> `odom_topic:=/odom_true`、`use_odom_twist:=false`、`startup_spin:=false`、
> `drive_mode:=angle`、`control_mode:=direct`、`v_max=0.28`。

## 1. 为什么要用 `/odom_true`

Gazebo `TrackedVehicle` 的 `/model/ugv/odometry` 是按**履带指令速度**积分的：
履带打滑/被卡时它照样“前进”。原 `concave_26` 就是这种情况——机器人 5 cm 埋进地形，
`/odom` 仍然积到 25.9 m，A3D 把同一帧点云按漂移位姿反复叠进局部图，h 塌缩，
最后报 FAILED/ABORT。3D 图上的“翻脊线”是这条漂移轨迹画在地形上的结果。

本目录用 URDF 新增的 `gz-sim-odometry-publisher-system`（`/odom_true`，
模型世界真值）重跑，A3D/A3D-E 的 launch 新增 `odom_topic` / `use_odom_twist`
参数；默认仍是旧 `/odom`，不影响既有实验。

## 2. 结果

| 指标 | A3D | A3D-E |
| --- | ---: | ---: |
| 最远 x | **10.52 m** | 10.60 m |
| 路径长度 | 10.7 m | 15.9 m |
| 终点误差 | 15.48 m | 15.40 m |
| 导航状态 | **FAILED @94.9 s**（震荡 11–17 次/10 s） | **ABORT @116.5 s**（D3 → ESCAPE 超时） |
| ESCAPE | — | 32.3 s D3 触发，sector 2 |

- A3D：不再跨越脊线，卡在 U 形凹口（x≈10.5 m）；
- A3D-E：D3 在 x≈4.2 m 就触发（粗糙基底上 `theta` 抖动），ESCAPE 后仍开到凹口，
  120 s 超时 ABORT。**还没有实现“从一旁绕过”**。

## 3. 计算耗时

- `a3d_core.evaluate` 在 4483 点上 **44 ms**（cProfile：`median` 12 ms、SVD 7 ms）；
- 端到端 `proc` 中位数 **100–150 ms**（含 15 m 局部图提取、CSV、RViz marker），
  20 Hz（50 ms）跑不动，CSV 平均约 16 Hz；
- 不录 `debug_dir` 反而更快到凹口、地图更密，`proc` 中位数 **144 ms**（不是更快）。
- 说明：**“计算太慢”是真实存在的**，会放大凹口处的震荡；但它不是“翻脊线”的原因。

## 4. 文件

```
concave_26_true/
├── a3d.csv / a3d.log          # 真值 A3D，FAILED @94.9 s
├── a3de.csv / a3de.log        # 真值 A3D-E，ABORT @116.5 s
├── escape.csv                 # A3D-E 状态
├── debug/a3d, debug/a3de      # 中途快照
└── ../figures/path3d_concave_26_true_a3d.png / _a3de.png
```

## 5. 下一步

1. A3D-E 的 D3/D4 加“是否真有进展”门控（A3D 在 x≈4 m 仍在前进，不应触发）；
2. ESCAPE 的虚拟扇区选择需要能选出“绕行”方向（当前偏目标项会把它继续推向墙）；
3. 降低单帧耗时（`evaluate` 的 median/SVD 热点、6 m 提取）后再谈 20 Hz；
4. 旧 `concave_26/` 的数据与图不应再用于论文结论。
