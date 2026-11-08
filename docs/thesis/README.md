# 多地形长距离仿真结果（论文留档）

> 目的：在 190 mm × 280 mm、雷达 195 mm/5° 的实车尺度模型上，用三张不同地貌的
> 160 m × 160 m 高度图跑 27–32 m 的长距离 A3D 导航，保留 CSV、参数、轨迹/TFSH 和
> 地形图，便于论文直接引用。
>
> 最新一次四场景（N=24、r_max=6、sigmoid λ、v0.28、V 直控、中途极坐标/SLAM/CELL/3D
路径）见 **[latest/README.md](latest/README.md)**；该批数据在**路径硬门控之前**采集，
当前代码已加入 flatness 门控。20 Hz 门控后 slalom 测试见
**[freq20/README.md](freq20/README.md)**。本页 27–32 m 数据为 2026-11-06 旧配置留档。

数据采集时间：2026-11-06（v_max=0.30、履带接地 0.28 m 近似、连续速度模式）。
> 2026-11-08 最新配置：接地 130 mm、左 2.0/右 1.9 rps、v_max=0.28；
> A3D 改为 N=24、r_max=6 m、sigmoid λ（λ∈[0.20,2.00]）；新增 `V,<l>,<r>` 直控。
> 长距离趋势仍可用，定量结果需按新配置重跑；行走策略对比见 `smoothness/README.md`。

## 1. 实验设置

- 车体：190 mm × 280 mm，约 1.84 kg（估算），履带中心距 150 mm；
- 雷达：Mid-360 近似，640×32，10 Hz，光学中心 195 mm，前倾 5°；
- A3D（数据采集时）：`N=40` 条 path，path 宽 `0.57 m = 3× 车宽`；`r_min=1.0 m`，`r_max=8.0 m`，
  `cell_size=1.0 m`；`v_max=0.30 m/s`，`goal_tolerance=0.5 m`；
- 局部图：0.15 m 栅格、R=15 m、20 s 窗口；
- 运行模式：**Gazebo 连续速度模式（`drive_mode=velocity`）**，用于隔离路径规划器与
  下位机动作量化；下位机动作模式另有 6 m 实验（`docs/LOWER_INTEGRATION.md`）。

## 2. 三张地形

| 地形 | 设计 | 目标 | 文件 |
| --- | --- | --- | --- |
| Rolling hills | 路径两侧 ±7 m 的 3 个缓丘，H=1.0–1.3 m，σ=3.5–4 m | 28 m | `heightmap_rolling.png` / `a3d_rolling.sdf` |
| Valley corridor | 两侧 ±6.5 m 的三对长脊，H=1.4 m，σ=4 m，中间形成走廊 | 32 m | `heightmap_valley.png` / `a3d_valley.sdf` |
| Slalom hills | 路径 ±3.5 m 交替 4 个丘，H=1.0 m，σ=2.5 m | 28 m | `heightmap_slalom.png` / `a3d_slalom.sdf` |

> 每张图额外在 (70, 70) 放了一个 H=3.0 m 的远峰。这是为了绕开 Gazebo/DART
> heightmap 碰撞的一个数值问题：最大高度较低（约 <2.4 m）的 heightmap 在 Bullet
> 下无法稳定生成碰撞面，机器人会直接穿地；远峰把高度范围抬到 3.5 m 后碰撞正常。
> 该远峰在 70 m 外，不参与 28–32 m 的导航。

![terrain comparison](figures/terrain_3d.png)

## 3. 结果

| 地形 | 路径长度 | 时间 | 终点误差 | 到达(≤0.5 m) | 平均速度 | v_R 均值 |
| --- | ---: | ---: | ---: | :---: | ---: | ---: |
| Rolling hills | 27.03 m | 181.4 s | 1.558 m | ❌ | 0.149 m/s | 0.601 |
| Valley corridor | 31.68 m | 180.4 s | **0.422 m** | ✅ | 0.176 m/s | 0.319 |
| Slalom hills | 31.04 m | 181.5 s | **0.459 m** | ✅ | 0.171 m/s | 0.210 |

![trajectory comparison](figures/comparison.png)

- **Valley / Slalom**：A3D 在 31–32 m 路径上到达 0.5 m 容差；
- **Rolling**：在 (26.99, 1.19) 附近进入 A3D 的合力塌缩型局部极小
  （θ≈+141°，v_R≈0.03），最终停在 1.56 m，未进入 0.5 m 容差。这不是跟踪失败，
  而是 A3D 基线在“目标前有侧向丘体”时的已知局部极小；正好作为 A3D-E 的对照样本。
- 三组平均速度 0.15–0.18 m/s，低于 `v_max=0.30`，因为 A3D 在丘体/走廊附近
  `v_R` 下降，且 40 条 path 的 `h` 计算更保守。

### 单次运行的四联图

| Rolling | Valley | Slalom |
| --- | --- | --- |
| ![rolling](figures/rolling_result.png) | ![valley](figures/valley_result.png) | ![slalom](figures/slalom_result.png) |

每张图包含：轨迹叠加地形（颜色=时间）、A3D 速度/`v_R`、TFSH 直方图、TFSH 极坐标视图。

## 4. 数据文件

```
docs/thesis/
├── README.md
├── summary.csv / summary.json       # 汇总指标
├── make_figures.py                  # 重新生成 comparison / terrain_3d
├── data/
│   ├── rolling/ rolling.csv + params.json
│   ├── valley/  valley.csv  + params.json
│   └── slalom/  slalom.csv  + params.json
├── figures/
│   ├── comparison.png
│   ├── terrain_3d.png
│   ├── rolling_result.png
│   ├── valley_result.png
│   └── slalom_result.png
└── maps/heightmap_*.png
```

CSV 列：`t,x,y,yaw,dist,theta,v_ratio,v,state,i_goal,z,icp_rmse,h0..h39`。

## 5. 复现

```bash
source install/setup.bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_valley.sdf goal_x:=32 goal_y:=0 v_max:=0.30 spawn_z:=0.65 \
  drive_mode:=velocity \
  log_csv:=$PWD/docs/thesis/data/valley/valley.csv
```

重新出图：

```bash
ros2 run a3d_nav plot_a3d_run --csv docs/thesis/data/valley/valley.csv \
  --heightmap src/ugv_gazebo/worlds/heightmap_valley.png --goal 32 0 \
  --out docs/thesis/figures/valley_result.png
python3 docs/thesis/make_figures.py
```

## 5.1 行走策略对比

同一 6 m 场景的 actions vs `V` 直控平顺性对比见
[smoothness/README.md](smoothness/README.md)：actions 的 Jerk/偏航抖动更低，direct
完成时间约一半、终点更准。当前默认 actions。

## 6. 写论文时的注意

1. 三组实验是 **Gazebo 连续速度模式**，不是下位机 `F/L/R` 动作模式；后者在
   `docs/LOWER_INTEGRATION.md` 的 6 m 实验中单独验证。写论文时应分别说明
   “规划器性能”和“下位机接口适配”，不要把两者混为一个控制周期。
2. Rolling 的失败是 A3D 局部极小，不是 ROS/跟踪失败；可作为 A3D-E 的动机。
3. 地形中的远峰是 Gazebo heightmap 碰撞的工程 workaround，不是导航地形的一部分；
   论文中可只画 |y|≤12 m、x≤35 m 的裁剪图（本目录图已裁剪）。
4. 质量/惯量为估算；雷达/车体尺寸为实测。若后续称重，改 `ugv.urdf.xacro` 后重跑，
   表中数值会小幅变化。
