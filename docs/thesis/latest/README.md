# 最新配置四场景实验（2026-11-08）

> 配置：190×280 mm 车体、Mid-360 195 mm/5°、N=24、r_max=6 m、M=5、sigmoid λ
> （λ∈[0.20,2.00]）、v_max=0.28 m/s、履带接地 130 mm、左右限幅 2.0/1.9 rps、
> 下位机 `V` 直控（30 Hz），局部 SLAM R=15 m、0.15 m 栅格、40 s 窗口。
>
> **注意：本目录数据采集于路径硬门控（flatness threshold）之前**；当前代码已加入
> 可通行 path 门控，定量结果会变化，需重跑。门控 smoke test：6 m 37.6 s/0.66 m，
> 25° 合成坡候选为 0。

## 1. 场景与结果

| 场景 | 目标 | 路径 | 时间 | 终点误差 | 到达 ≤0.5 m | 平均速度 | 启动自转 |
| --- | ---: | ---: | ---: | ---: | :---: | ---: | :---: |
| Main course | 22 m | 22.69 m | 219.3 s | **0.362 m** | ✅ | 0.103 m/s | 是 |
| Rolling hills | 26 m | 25.59 m | 196.1 s | **0.434 m** | ✅ | 0.130 m/s | 否 |
| Valley corridor | 32 m | 31.64 m | 230.8 s | 0.601 m | ❌ | 0.137 m/s | 否 |
| Slalom hills | 28 m | 32.35 m | 209.4 s | **0.470 m** | ✅ | 0.155 m/s | 否 |

- **Valley** 最终 0.601 m，差 0.101 m 未进 0.5 m 容差；终点附近出现 A3D 局部
  极小/朝向振荡，不是跟踪发散。
- 主场景使用 360° 启动自转；Rolling 的启动自转在 130 mm 接地/限速下会让初始
  h 塌缩（实测 0.14、v_R→0），因此 Rolling/Valley/Slalom 关闭启动自转，靠行驶
  过程建图。这是当前配置下仍待解决的初始化问题。

![four scenarios](figures/comparison_latest.png)

## 2. 中途极坐标图（TFSF / λ）

每张图取 `snapshot_01.pkl`（约第 1200 帧，中段），左图为 sector×cell 的
`λ_i·TI(i,k)` 辐射热力图，右图为 `h_i` 与 `λ_i`（右轴 0–2.0），叠加合力方向。

| Course | Rolling |
| --- | --- |
| ![polar course](figures/polar_course.png) | ![polar rolling](figures/polar_rolling.png) |

| Valley | Slalom |
| --- | --- |
| ![polar valley](figures/polar_valley.png) | ![polar slalom](figures/polar_slalom.png) |

## 3. 中途 CELL 吸引力图

`λ_i·TI(i,k)` 的矩阵形式：纵轴 sector（角度），横轴径向 cell；色标 0–2.0。
可以清楚看到 sigmoid 的目标扇区峰值，以及远场 cell 的衰减/遮挡。

| Course | Rolling |
| --- | --- |
| ![cell course](figures/cell_course.png) | ![cell rolling](figures/cell_rolling.png) |

| Valley | Slalom |
| --- | --- |
| ![cell valley](figures/cell_valley.png) | ![cell slalom](figures/cell_slalom.png) |

## 4. 中途点云 SSLAM 图

左：当前单帧 Livox（放射状稀疏）；右：融合局部地图（0.15 m 网格，历史帧补满）。
颜色为车体系 z，红三角为机器人原点。

| Course | Rolling |
| --- | --- |
| ![slam course](figures/slam_course.png) | ![slam rolling](figures/slam_rolling.png) |

| Valley | Slalom |
| --- | --- |
| ![slam valley](figures/slam_valley.png) | ![slam slalom](figures/slam_slalom.png) |

## 5. 路径 3D 可视化

地形表面 + 红色轨迹 + 起点/终点；每个场景独立保存。

| Course | Rolling |
| --- | --- |
| ![path course](figures/path3d_course.png) | ![path rolling](figures/path3d_rolling.png) |

| Valley | Slalom |
| --- | --- |
| ![path valley](figures/path3d_valley.png) | ![path slalom](figures/path3d_slalom.png) |

## 6. 四联图（轨迹 + 速度 + TFSH + 极坐标）

- `figures/trajectory_course.png`
- `figures/trajectory_rolling.png`
- `figures/trajectory_valley.png`
- `figures/trajectory_slalom.png`

## 7. 数据留存

```
docs/thesis/latest/
├── README.md
├── summary.csv / summary.json
├── make_latest.py                 # 重绘 SLAM/CELL/path3d/comparison
├── course/  course.csv  params.json  snapshot_00..02.pkl
├── rolling/ rolling.csv params.json  snapshot_00..02.pkl
├── valley/  valley.csv  params.json  snapshot_00..02.pkl
└── slalom/  slalom.csv  params.json  snapshot_00..02.pkl
```

- CSV：`t,x,y,yaw,dist,theta,v_ratio,v,state,i_goal,z,icp_rmse,h0..h23`；
- pkl：`params/pose/scan/cloud/ti/h/lam/force/...`，可直接用
  `plot_a3d_debug` 复现；
- `snapshot_01.pkl` 就是本页所有中途图使用的快照。

## 8. 复现

```bash
source install/setup.bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0 v_max:=0.28 spawn_z:=0.65 \
  drive_mode:=angle control_mode:=direct \
  debug_dir:=$PWD/docs/thesis/latest/course dump_every:=600 dump_max:=8 \
  log_csv:=$PWD/docs/thesis/latest/course/course.csv

ros2 run a3d_nav plot_a3d_debug \
  --snapshot docs/thesis/latest/course/snapshot_01.pkl \
  --out-prefix docs/thesis/latest/figures/polar_course --which tfsf

python3 docs/thesis/latest/make_latest.py
```

## 9. 写论文时的注意

1. 四个场景均为 **V 直控**；actions 的平顺性对比另见
   `docs/thesis/smoothness/README.md`，不要混用两套控制结论。
2. Valley 的 0.601 m 应如实写成“未进入 0.5 m 容差、终点附近振荡”，不要写成到达。
3. Course 使用启动自转，其余三个关闭；Rolling 的启动自转失败原因（130 mm 接地
   + 限速下初始 h 塌缩）应在论文中作为初始化策略的局限说明。
4. 地形远峰 (70,70) 是 Gazebo heightmap 碰撞的工程 workaround，已裁剪在
   x≤35 m、|y|≤12 m 的图外。
