# A3D 吸引力势场寻路 · 复现备忘录

> **V2 提示（2026-11-30）**：本文的 §2.5（IMU/里程计）、§6.3（2.5D 局部地图）、
> §11（LocalMap/ICP）属于 V1.x。V2 已删除这些实现，改由 FAST-LIO2 提供 iEKF
> 位姿与 15 m 局部点云图；A3D 七模块/公式本身不变。见
> **[A3DE_FASTLIO_MIGRATION.md](A3DE_FASTLIO_MIGRATION.md)**。

> 项目：基于 A3D 的地面机器人无先验地图非结构化地形自主导航方法
> 本次范围：**A3D 基线算法的“地形自由空间吸引力 + 转向因子”寻路部分**，在 ROS 2 + Gazebo 中用 Livox Mid-360 激光雷达替代原文 RealSense D455。
> 环境：Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty (gz-sim 10.5) / Python 3.14 + NumPy
> 日期：2026-10-20（初版）；**2026-11-06 实车尺度重标定**
> 结论：**概念已跑通**。旧 0.82 m 大模型主场景到达误差 1.48 m；当前 0.19 m 实车尺度模型 6 m 目标到达误差 **0.46 m**（含 360° 启动自转建图）。正对陡丘场景仍作为 A3D-E 的基线对照。

---


## 0.0 2026-11 实车尺度重标定（当前基线）

> 本节是当前仿真基线。§1–§11 中仍保留 2026-10 的 0.82×0.42 m / 雷达 0.70 m / 20° / N=20
> 大模型实验记录；凡与本表冲突处，以本节为准。

| 项 | 当前值 |
| --- | --- |
| 车体 | 190 mm（宽）× 280 mm（长）× 100 mm（高，假设） |
| 履带 | 中心距 150 mm，带宽 40 mm，轮径 50 mm，接地长 **130 mm**；左 2.0 / 右 1.9 rps（0.314/0.298 m/s） |
| 质量/惯量 | 车体 1.2 kg、单条履带 0.25 kg、传感器 0.14 kg，总约 **1.84 kg**（估算，待实测） |
| 雷达 | 光学中心离地 **195 mm**，前倾 **5°**（`lidar_pitch=0.0873`） |
| 近场地面 | 水平 1.59 m；5° 前倾 **0.92 m**；上半 FOV 仍有 +47° |
| path 宽 | **0.57 m = 3× 车宽**（`robot_width`） |
| path 数 | **N=24**；15°/条，第0条沿车头0°；24×5=120 cell |
| A3D 半径 | `r_min=1.0 m`，`r_max=6.0 m`（局部 SLAM 仍 R=15 m），`cell_size=1.0 m`，M=5 |
| 控制 | `v_max=0.28`，`v_min=0.18`，`lookahead=1.0`，`max_yaw_rate=0.8`，`goal_tolerance=0.5`；**默认 direct V** |
| 地图 | `map_res=0.15 m`，R=15 m，**40 s 窗口**，`min_point_range=0.5 m` |
| 启动 | 360° 自转建图（`L,90`×4；接地 130 mm 后约 30–33 s），转完再导航 |
| 实测（6 m 目标） | 门控+目标对齐后 direct 约 54.2 s/0.46 m；20 Hz 单帧中位数 28.9 ms |
| path 数取舍 | 用户要求 N=24 降算力；单帧 28.9 ms（20 Hz）。需要更细角分辨率时可增至 40/60，代价是耗时 |

**5° 前倾的由来**：195 mm 高度、−7° 下视边缘，水平安装近地 1.59 m；A3D 的 `r_min=1.0 m`
要求近地 ≤1.0 m。5° 前倾把近地压到 0.92 m，同时车体顶面仅 0.14 m，最低射线 12° 不会
被车体挡住；再大角度只会压缩上方 FOV，没有必要。

**启动自转后初始 h 偏低**（约 0.28）是 1 m 近场 + 5° 小倾角 + 自转点云时间对齐的综合结果；
机器人开始移动后 h 升到 0.5–0.7，不影响到达。后续可把自转速度降到 0.4 rad/s 再优化。

---

## 0. 一页结论

| 项目 | 结果 |
| --- | --- |
| 算法链路 | SS-Map → 坡度（SVD）→ TFSI → TFSH → TFSF → 转向因子 → 合力/速度 → 履带差速控制，全链路在 ROS 2 中闭环 |
| 感知 | Livox Mid-360 近似：360° × (−7°~+52°)、10 Hz、640×32 射线；**195 mm 高度、前倾 5°** |
| 场景 A（主） | 旧 0.82 m 大模型：26.1 m / 118 s / 1.48 m；当前 0.19 m 小模型 6 m：actions 81 s/0.80 m，V 直控 42 s/0.44 m（见 §0.0） |
| 场景 B（对照） | 陡丘正对目标线：机器人前进 2.4 m 后 **v_R→0.034，原地停住**，复现 A3D 的合力塌缩型局部极小 |
| 平地基线 | 平地直行，h≈0.96，v_R≈0.63，无侧向漂移 |
| 局部地图 | 2.5D 高程图（**0.15 m**，R=15 m，**40 s 窗口**），IMU 水平化 + 里程计预测 + 高度 ICP；当前 N=24 时 **120/120** cell 有效 |
| DBSCAN | 在融合地图的扇区投影上实现；遮挡场景实测截断 1.8 m 阴影，丢弃 12 点 |
| 过程可视化 | 局部地图/单帧对比、DBSCAN 前后、TFSF 辐射热力图、cell SVD 点+平面（见 §11） |
| 单帧耗时 | 当前 N=24、voxel 0.20 m、20 Hz：**28.9 ms/帧中位数**（P95 40.4 ms） |
| 单元测试 | 17 项（含 sigmoid λ；坡度、水平化、平地、30° 坡、垂直墙、DBSCAN、ICP）全部通过 |

图 1：主场景轨迹与 TFSH（左：轨迹叠加地形；右上：A3D 速度/速度系数；下：TFSH 直方图与极坐标视图）。

![主场景结果](a3d_course_result.png)

图 2：正对陡丘场景（陷阱）——位置停滞、v_R 塌缩。

![陷阱场景结果](a3d_trap_result.png)

---

## 1. 复现范围与模块对照

原文的七个模块与本次实现的对应关系：

| # | 论文模块 | 本次实现 | 状态 |
| --- | --- | --- | --- |
| 1 | SS-Map 方形扇区地图 | `a3d_core.evaluate()`：当前 N=24 条宽 R_w=0.57 m 的矩形走廊，每条沿径向分 M=5 个 cell | ✅ 完整 |
| 2 | DBSCAN 遮挡过滤 | 融合局部地图上的 DBSCAN + 前向间隙截断；单帧稀疏时退化为高差检测 | ✅ V1.1 已实现（§11.3） |
| 3 | 地形特征识别（SVD 坡度） | 每个 cell 取 3D 点做 SVD 平面拟合，方向性倾角 `atan2` | ✅ 完整（按论文修正定义） |
| 4 | TFSH | `h_i = mean(TI over visible cells)`（可切回论文的 M 归一化） | ✅ 可切换 |
| 5 | TFSF | `f_i = h_i² · u_i` | ✅ 完整 |
| 6 | 转向因子 | 环形三角波 `λ_i = max(0, 1 − 2 d_cyc/N)`，可切换平方形式 | ✅ 可切换 |
| 7 | 行驶参数 | `F_R = Σ λ_i h_i² u_i`、`θ_R = atan2(F_y, F_x)`、`v_R = ‖F_R‖/‖Σλ_i u_i‖`、`V = v_R V_max` | ✅ 完整 |

**未复现**：原文的实验数据对标（E1）、真实 D455 参数标定、GNSS 目标方位层、A3D-E 逃逸。它们属于后续阶段。

---

## 2. 关键公式（与代码一一对应）

### 2.1 坐标与扇区

车体水平化坐标系（gravity-aligned body frame）：`x` 前、`y` 左、`z` 上，原点 `base_link`。

- 第 `i` 个扇区方向角 `α_i = i·2π/N`（从 +x 逆时针）。
- 点在该扇区局部系的坐标：

```
lateral = −sin(α_i)·x + cos(α_i)·y
radial  =  cos(α_i)·x + sin(α_i)·y
```

- 扇区归属：`|lateral| ≤ R_w/2`，`radial ∈ [r_min, r_max]`。
- 每个 cell 的径向窗口：`[r_min + k·L_cell, r_min + (k+1)·L_cell]`，`k=0..M−1`。

### 2.2 坡度（按开题报告的修正定义）

```
P = atan2(-η_y, η_z)        # >0 上坡/仰角，<0 下坡/俯角
R = atan2(-η_x, η_z)        # 侧向横滚坡度
```

其中 `η=(η_x,η_y,η_z)` 是 cell 内点集 SVD 最小奇异向量（法向）。平地二者均为 0；纯上坡只触发 P；纯侧坡只触发 R。

> 代码还提供 `slope_mode: literal`，按原文字面 `P=cos⁻¹(η·a), R=cos⁻¹(η·b)` 计算，用于复现辨析/E1 对照。该模式下平地会被判为 90°/0° → 不可通行，单元测试已固化这一现象。

### 2.3 TFSI / TFSH / TFSF

```
PI = 1 − P/R_pitch   (P ≤ R_pitch, 否则 0)
RI = 1 − R/R_roll    (R ≤ R_roll, 否则 0)
TI = PI · RI

h_i = (1/M) Σ_k TI(i,k)                      # 论文形式
   或 mean(TI(i,k) for visible cells)        # 本实现默认，见 §6.1

f_i = h_i² · u_i,  u_i = (cos α_i, sin α_i)
```

### 2.4 转向因子、合力与速度

```
d_cyc = min(|i−i_goal|, N−|i−i_goal|)
λ_i   = max(0, 1 − 2·d_cyc/N)                 # triangle
      或 max(0, 1 − 2·d_cyc/N)²               # squared（本实验采用）

F_R = Σ λ_i h_i² u_i
θ_R = atan2(F_Ry, F_Rx)
SF_total = ‖Σ λ_i u_i‖
v_R = ‖F_R‖ / SF_total
V   = v_R · V_max
```

> 原文 `θ_R = atan2(F_x,F_y)` 是因为其扇区以 +Y 为径向；本文以 +X 为径向，故用 `atan2(F_y,F_x)`，两者在各自坐标系中等价。

### 2.5 与 IMU / 里程计的关系

- **水平化**：由 IMU 四元数 `q` 求车体系中的重力方向 `up = R(q)ᵀ·(0,0,1)`，再用 Rodrigues 最小旋转把 `up` 转到 +z。只去 roll/pitch，保留车体航向。
- **航向**：`i_goal` 的基准航向用 **IMU 航向**（扇区在真实车体系中），位置用轮式 `/odom`。
- **目标方位**：`β = atan2(g_y−y, g_x−x) − yaw_imu`，`i_goal = round(β/θ) mod N`。

> 早期版本用轮式里程计 yaw 计算 β，履带打滑导致扇区与目标错位，是本次调试中最重要的一个坑。

---

## 3. 代码结构

```
src/a3d_nav/
├── a3d_nav/
│   ├── a3d_core.py       # 纯 NumPy：扇区、SVD 坡度、DBSCAN、TFSI/TFSH/TFSF、转向因子
│   ├── local_map.py      # 2.5D 局部地图：预测、高度 ICP、插入/裁剪、融合点云提取
│   ├── a3d_node.py       # ROS 2 节点：TF/IMU 水平化、局部地图、目标方位、控制、快照
│   ├── plot_run.py       # 离线绘图（轨迹 + 速度 + TFSH）
│   └── plot_debug.py     # 过程图：DBSCAN 前后 / TFSF 热力图 / cell SVD / 地图对比
├── launch/a3d_demo.launch.py
├── config/a3d_params.yaml
├── config/a3d.rviz
├── test/test_a3d_core.py
├── scripts/              # a3d_node / plot_a3d_run / plot_a3d_debug 入口封装
├── CMakeLists.txt        # ament_cmake_python 安装（ARM 通用）
└── package.xml
```

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/livox/lidar/points` | `sensor_msgs/PointCloud2` | 输入（已清洗，`livox_clean` 输出） |
| `/livox/imu` | `sensor_msgs/Imu` | 水平化与航向 |
| `/odom` | `nav_msgs/Odometry` | 位置、目标距离 |
| `/cmd_vel` | `geometry_msgs/Twist` | 履带底盘控制 |
| `/a3d/markers` | `visualization_msgs/MarkerArray` | 扇区（按 h 着色）、合力、朝向、目标 |
| `/a3d/status` | `std_msgs/String` (JSON) | 状态、h 向量、θ、v_R、i_goal |
| `/a3d/theta`, `/a3d/v_ratio` | `std_msgs/Float32` | 曲线记录 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz 点选目标（覆盖参数） |

CSV 列：`t,x,y,yaw,dist,theta,v_ratio,v,state,i_goal,h0..h19`。

---

## 4. 激光雷达替代 ToF 相机的处理

原文 D455：前向窄视场、密集深度图、安装偏移 `T=(0,0,0.4)`。本次 Mid-360：

| 项 | 取值/处理 |
| --- | --- |
| 点云 | 10 Hz，640×32 射线（约 20.5 万射线/秒，接近真机 20 万点/秒） |
| 视场 | 水平 360°，垂直 −7°~+52° |
| 安装 | 车体上方，光学中心离地 **195 mm**，**前倾 5°**（`lidar_pitch=0.0873`） |
| 近场 | 水平时 1.59 m；5° 前倾后最低光束 −12°，地面可见距离 **0.92 m** |
| 后向盲区 | 5° 小倾角 + 0.19 m 小车体，后向不再有旧方案的 120° 盲区 |
| 规划半径 | `r_min=1.0 m`，`r_max=6.0 m`，`L_cell=1.0 m`，M=5 |
| 有效点 | 单帧清洗后约 2–4 千点；近场 cell 约 20–1000 点，远场 cell 可能为 0 |

**为什么是 5°**：195 mm 高度下水平安装的近地就是 **1.59 m**，已经接近旧 `r_min=1.6`；当前把 `r_min` 降到 1.0 m，水平安装的 1.0–1.59 m 会缺地面点。5° 前倾把近地压到 **0.92 m**，覆盖 `r_min=1.0`，同时上方 FOV 仍有 +47°，几乎不付代价。继续加大到 20° 会把上半 FOV 压到 32°，对 195 mm 的小车没有必要。

**代价**：5° 下后向几乎无盲区；如果以后把 `r_min` 再降到 0.8 m，可把前倾加到 7–8°。

这一取舍与开题报告 §6.3 的“雷达视场与安装”风险条目一致，建议在论文中明确写成 **“A3D 复现的传感器适配约束”**。

---

## 5. 参数表（`config/a3d_params.yaml`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `n_sectors` | 24 | 当前值；用户要求降算力，15°/条 |
| `robot_width` / `robot_length` | 0.57 / 0.28 m | path 宽 = 3× 190 mm 车宽 / 车长 |
| `r_min` / `r_max` | 1.0 / 6.0 m | 195 mm/5° 下近地 0.92 m；A3D 场半径缩小，局部 SLAM 仍 R=15 m |
| `cell_size` | 1.0 m | M=5（r_max=6） |
| `r_pitch_up_deg` / `r_pitch_down_deg` / `r_roll_deg` | +20° / 12° / ±10° | 稳定性硬约束（绝对重力系，实车包络） |
| `min_points` | 6 | 24 条路径仍会把点云分得较散 |
| `max_cell_height_range` | 0.45 m | 垂直障碍/陡坎判定 |
| `slope_mode` | directional | 论文修正的 atan2 定义 |
| `steering_mode` | sigmoid | 终点 logistic 集中；λ∈[0.20,2.00] |
| `lambda_min` / `lambda_max` | 0.20 / 2.00 | 上下限同时上调，避免地形局部极小 |
| `sigmoid_k` / `center_frac` | 1.2 / 0.06 | 越靠近终点越集中 |
| `h_mode` | valid_mean | 只在可见 cell 上平均 |
| `v_max` / `v_min` | **0.28** / 0.18 m/s | 右履带 1.9 rps ≈0.298 m/s，留少量余量 |
| `goal_envelope` | 0.0 rad | 关闭；由候选 path 选择代替 |
| `flatness_threshold` | 0.92 | cos(pitch)cos(roll)，绝对重力系（20/12/10 包络） |
| `dbscan_enabled` | true | 6 m path 遮挡/高台截断 |
| `min_path_cells` | 2 | 至少两个有效 cell |
| `require_near_cell` | true | 最近 cell 必须可通行 |
| `lookahead` | 1.0 m | 小 190 mm 底盘 |
| `theta_lpf` | 0.6 | 力方向一阶低通（旧值权重） |
| `goal_tolerance` | 0.5 m | 当前小模型到达判定 |
| `deadlock_v_ratio` | 0.005 | 合力塌缩判定；长距离实验用低阈值避免过早停 |

---

## 6. 相对原文的简化与理由

### 6.1 h 的“可见 cell 均值”

原文 `h_i = (1/M)Σ TI`。但本雷达在 5° 前倾 + 80 条窄路径下，远场 cell 经常没有点（地面环间隔随距离增大），按 M 归一化会把“看不见”误判为“不可通行”，前向 h 被系统性压低，机器人会转向侧向空旷区并在目标与空旷区之间形成对抗。

实现改为：

```
h_i = mean(TI(i,k) for cells with ≥ min_points)，且要求至少 2 个有效 cell
```

`h_mode: paper` 可切回原文形式。此改动是**感知适配**，不是算法思想改变；在点云稠密的 D455 上二者近似一致。

### 6.2 DBSCAN 遮挡过滤（V1.1 已实现）

- **单帧不可用**：Mid-360 单帧是离散同心环，径向环间距远大于 DBSCAN 的 ε，直接套用会把环间空隙误判为遮挡、截断正常地形。
- **在融合地图上实现**：V1.1 的 2.5D 局部图（§11）把多帧点云按 0.15 m 网格融合，环间空隙被填满；在每个扇区的 `(lateral, radial)` 投影上跑 DBSCAN（`eps=0.35 m, min_samples=3`），按簇的最大径向距离排序，遇到 `gap>0.40 m` 即截断该簇及其以远（论文 Eq. 9–11）。
- **实测**：遮挡场景 `a3d_occlusion.sdf`（矮墙 + 浅台阶）中，扇区 2 的 1.7–4.5 m 保留、6.4–8.0 m 被丢弃（gap 1.8 m，12 点），见 §11.3 图。
- **保留的兜底**：cell 内 `z` 跨度 > 0.45 m 仍直接判垂直障碍；SVD 前做中值去离群 + 残差重拟合。
- **局限**：尚未验证论文中 0.1/0.2 m 深坑的区分；DBSCAN 的簇数/间隙对地图密度敏感，换传感器需重新标定 `eps`、`min_samples`、`gap`。

### 6.3 多帧融合：机器人中心 R 半径的 2.5D 局部地图（V1.1）

单帧的问题很实际：Livox 在 5–8 m 的径向环间距可达 1–2 m，远场 cell 经常没有点；5° 小倾角没有旧方案的后向 120° 盲区，但近场环仍稀；车体俯仰/横滚变化时直接叠帧会沿 z 拖影（实测把平坡拟合到 15–22°）。

V1.1 改为 **机器人中心的 2.5D 局部高程图**（不是完整 3D SLAM）：

- 每帧：IMU 去 roll/pitch → 车体系点云；轮式里程计预测 `x,y`；IMU 航向给 `yaw`；可选高度 ICP 修正 `z`（默认关闭，见 §11.2）；
- 以 0.15 m 网格、`R=15 m` 插入；**只保留 R 内、最近 20 s 的格子**，范围外自动删除，内存有界；
- A3D 的输入改为 `extract()` 出来的融合表面点云，单帧仅作回退（`use_map_for_a3d:=false`）。

这解决了“角度/射程有限、俯仰过大”的主要矛盾：远处和侧后方由历史帧补齐，坡度在稠密网格上拟合；但**仍不做运动畸变补偿**（单帧瞬时扫描），高速时坡度仍会抖。

### 6.4 控制器层的三个工程约束

A3D 输出的是 `θ_R` 与 `V`，而 Gazebo 需要 `cmd_vel`。为避免“力方向随车体转动而转动 → 越转越偏 → 合力塌缩”的正反馈，控制器加了：

1. **目标包络**：`θ_cmd = clip(θ_R, β_goal ± 0.6 rad)`。不改变 A3D 的 F_R 计算，只限制执行层偏离目标的幅度。
2. **巡航下限** `v_min=0.22 m/s`：履带静摩擦与 v_R 很小时的“蠕行”问题；A3D 的调速仍保留（v = max(v_min, V)）。
3. **一阶低通 + 纯追踪**：抑制逐帧坡度噪声导致的航向抖动。

这三项在论文中应作为 **“A3D 输出到履带底盘的运动学适配层”** 单独说明，避免与算法本体混淆。

### 6.5 目标来自里程计坐标，而非 GNSS 方位

本次只验证“吸引力场寻路”，目标以 `/goal_pose` 或参数 `goal_x/goal_y`（odom 系）给出。A3D 只需要目标方位角，后续把 `β_goal` 换成 GNSS 方位即可，接口已隔离在 `on_cloud()` 的几行内。

### 6.6 λ 采用平方形式

开题缓存 §5.1 指出原文式 (24) 的分段线性在远侧会出现负值/回绕歧义。本次默认 `squared`，在实验中比线性三角波晚约 2.5 s 塌缩、路径更贴近目标。`triangle` / `paper` 均可切换，建议在论文 E1 中做三者的逐扇区数值对比。

---

## 7. 实验与结果

### 7.1 主场景：偏置陡丘绕行（`world:=a3d_course.sdf`）

地形：平坦基底（0.5 m）+ 高斯陡丘（中心 (9, 3.5)，高 3.0 m，σ=1.8 m，局部坡度 >30°）；起点 (0,0)，目标 (22,0)。

```
ros2 launch a3d_nav a3d_demo.launch.py \
  world:=a3d_course.sdf spawn_z:=1.3 goal_x:=22 goal_y:=0 v_max:=0.6
```

结果（CSV 1 426 帧）：

- 到达：**终点误差 1.48 m**（阈值 1.5 m），路径长度 26.1 m，118 s 到达；
- 轨迹：先向右前方、再向南绕过丘体（最低 y≈−6.4），随后折返目标；全程未进入陡丘；
- v_R 在 0.06–0.65 之间波动：开阔段高、丘体附近低，符合“地形差自动减速”；
- h 向量：t=0 时前方 h≈0.6–0.9，丘体方向 h≈0.3–0.4，右侧空旷区 h≈0.9；这正是转向因子与自由空间力共同作用的证据（图 1 下）。

**V1.1 融合地图版**（`map_enabled:=true`, `use_map_for_a3d:=true`, `dbscan_enabled:=true`, `map_window:=20`）：同一路线 **25.3 m / 143 s，114 s 到达，终点误差 1.48 m**；v_R 0.06–0.80；有效 cell 70–100/140（单帧约 40）。轨迹与 TFSH 见 §11.6 图 7。

### 7.2 对照场景：正对陡丘（`world:=a3d_trap.sdf`）

地形：同样的陡丘放在 (10, 0)，正对起点—目标连线。

```
ros2 launch a3d_nav a3d_demo.launch.py \
  world:=a3d_trap.sdf spawn_z:=2.4 goal_x:=22 goal_y:=0 v_max:=0.6
```

结果（45.8 s）：

- 前进 2.4 m 后停住，**最终距目标 19.83 m**；
- `v_R` 从 0.46 降到 **0.034**，触发 `deadlock_v_ratio=0.05` → `STALLED`；
- 位置、航向不再变化（图 2）。

这就是开题报告 §4.2 的 **D1 合力塌缩型死锁**：目标扇区 h 低（陡丘），侧向 h 高，λ 与 h² 对抗，F_R→0，V→0。它是 A3D 的固有缺陷，**不是本次实现的 bug**，正好作为 A3D-E 的基线录像/数据。

### 7.3 平地基线

`world:=flat.sdf`，目标 10 m：h≈0.96、v_R≈0.63、θ_R≈0°，直行无漂移。

### 7.4 实时性

本机（VMware、8 核、3.3 GB、llvmpipe 软件渲染）单帧处理 **25–70 ms**（典型 30–50 ms；Python/NumPy，约 3–4 千点、140 个 cell 的 SVD）。规划 10 Hz 下有余量，但 RK3588 上需实测；优化顺序：减少有效 cell 数（已只算可见 cell）、SVD 向量化、把 `evaluate` 移植到 C++/NumPy 批处理。

---

## 8. 与开题/论文的衔接建议

1. **E1 复现对标**：把 `slope_mode=literal` 与 `directional` 在平地/15°/30° 三组地形上的 TFSH 画出来，直接作为“原文坡度定义不自洽、修正定义自洽”的数值证据（单元测试已固化最小版本）。
2. **λ 等价性**：用 `triangle` / `squared` / `paper` 三种模式对 N=20 全组合逐扇区导出 CSV，补上开题缓存 §5.1 要求的“最大绝对差 < 1e-12”记录（当前仅实现与单测，未做全组合导出）。
3. **A3D-E 接口**：本实现的唯一介入点就是 `evaluate()` 返回的 `i_goal` 与 `steering_weights()`。把 `i_goal` 改成虚拟扇区即可复用整条管线，符合开题“零侵入增强”的表述。
4. **陷阱数据**：`a3d_trap` 的 v_R 曲线可直接用于 D1 阈值标定（如 v_R < 0.05 持续 1.5 s）；D2 位置停滞、D3 航向振荡可用同一 CSV 计算。
5. **传感器章节**：把“195 mm 高度、5° 前倾、r_min=1.0 m”写成复现的传感器适配约束，并引用开题报告 §6.3 的视场风险条目。

---

## 9. 局限与下一步

- **后向盲区**：融合地图可把机器人转向后看到的历史点补进来，但**从未观测过的方向**仍然为空；要验证 A3D-E 的“向后绕行”仍需双雷达或可俯仰云台。
- **DBSCAN 只做了遮挡演示**：0.1/0.2 m 深坑的区分、簇参数标定尚未完成。
- **局部地图的 z 基准**：2.5D 图的绝对 z 是规范自由度；高度 ICP 在平坦地形不可观、会随机游走，V1.1 默认 `icp_mode=none` 固定 z 基准；上坡/长距场景需接 GNSS 高程或 IMU 垂直速度。
- **地图窗口/半径**：R=15 m、20 s 窗口是为 26 m 演示选的可视化折中；长距场景需重新设计（分层/多分辨率）。
- **无 GNSS**：目标方位来自 odom，尚未接 ATGM336H / EKF。
- **无运动畸变补偿**：高速或强机动时坡度会抖。
- **控制层约束**（goal envelope / v_min）会掩盖一部分 A3D 的原始行为；做消融时应分别关闭并记录。
- **未做真实地形 E1 的定量对标**（原文图表数字化比对）。

下一步优先级：
1. 接 GNSS 方位 + EKF（`robot_localization`），把目标换成经纬度；
2. 用本 trap 数据实现 D1/D2 检测 + 虚拟扇区，接入 A3D-E；
3. 补 DBSCAN/极坐标重采样，验证 0.1/0.2 m 坑；
4. 在 RK3588 上实测单周期，超 50 ms 再做 C++ 热点。

---

## 10. 复现步骤（Checklist）

```bash
# 1. 构建（x86_64 / arm64 通用；也可 ./build.sh）
cd ugv_tracked_sim
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 2. 单元测试
cd src/a3d_nav && python3 -m pytest test/test_a3d_core.py -q && cd ../..

# 3. 主场景（无界面；有桌面可去掉 headless）
ros2 launch a3d_nav a3d_demo.launch.py \
  headless:=true rviz:=false world:=a3d_course.sdf spawn_z:=1.3 \
  goal_x:=22 goal_y:=0 v_max:=0.6 \
  log_csv:=$HOME/.ros/a3d_course.csv

# 4. 陷阱对照
ros2 launch a3d_nav a3d_demo.launch.py \
  headless:=true rviz:=false world:=a3d_trap.sdf spawn_z:=2.4 \
  goal_x:=22 goal_y:=0 log_csv:=$HOME/.ros/a3d_trap.csv

# 5. 绘图
ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_course.csv \
  --heightmap src/ugv_gazebo/worlds/heightmap_a3d.png \
  --goal 22 0 --out a3d_course.png

# 6. 有桌面时打开 RViz 观察扇区/合力箭头
ros2 launch a3d_nav a3d_demo.launch.py rviz:=true

# 7. 过程可视化：录制快照并出图（V1.1）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_occlusion.sdf spawn_z:=0.6 goal_x:=22 goal_y:=0 \
  debug_dir:=$HOME/.ros/a3d_debug dump_every:=40

ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --out-prefix docs/a3d --which all
# -> a3d_dbscan.png / a3d_tfsf.png / a3d_svd.png / a3d_map.png
```

RViz 中点 “2D Goal Pose” 可实时改目标（发布 `/goal_pose`）。

---


---

## 11. V1.1：多帧局部点云融合、DBSCAN 与过程可视化

> 本节对应 2026-10-22 的增补：解决“移动后点云之间出现偏移”，并把 DBSCAN、TFSF、SVD 三个过程做成可复查的图。

### 11.1 问题与目标

单帧 A3D 在 Mid-360 上有三个硬约束：

1. **径向稀疏**：5–8 m 处相邻地面环可隔 1–2 m，远场 cell 常凑不满 SVD 点数；
2. **后向覆盖**：当前 5° 小倾角基本没有旧 20° 方案的后向盲区；主要限制变成近场 1 m 和 0.19 m 车体的遮挡；
3. **姿态/高度变化**：车体俯仰、横滚、上下坡时，若只按 yaw + 每帧 z 平移叠加，点云会沿 z 拖影——实测把平坡拟合成 15–22°，这是之前“移动后偏移”的主因。

目标不是做完整 SLAM（不回环、不做位姿图、不建全局图），而是 **机器人中心 R 半径内的局部点云 SLAM**：位姿由 IMU + 轮式里程计 + 高度 ICP 估计，只保留 R 内、最近时间窗内的格子，范围外删除。

### 11.2 局部地图与配准

实现：`src/a3d_nav/a3d_nav/local_map.py`（`LocalMap`）。

- **表示**：固定数组的 2.5D 高程网格（`res=0.15 m`、半宽 60 m），每格保存 `z`、`count`、`last_stamp`；地图坐标原点 = 首帧 `base_link`。
- **单帧处理**：TF 转到 `base_link` → IMU 四元数求重力 `up=R(q)ᵀ(0,0,1)` → 最小旋转水平化（只去 roll/pitch，保留 yaw）→ 得到车体系点云。
- **位姿预测**：`x,y` 由轮式里程计的增量累加；`yaw` 用 IMU 绝对航向（不是轮式 yaw，避免打滑漂移）；`z` 由 ICP 模式决定。实车 6 轴 IMU 的零偏可用 `yaw_source=fused` 做 ZARU + 零偏补偿，见 [YAW_P0](YAW_P0.md)。
- **配准**：point-to-height ICP，残差 `r = h(q_x,q_y) − q_z`，其中 `q = R(yaw)p + t`。提供三种模式：
  - `none`（**默认**）：固定 z 基准，只融合、不更新 z。2.5D 图的绝对 z 是规范自由度，平坦地面上高度 ICP 不可观，更新会随机游走（实测 30 s 漂 0.3–0.7 m），因此演示用 `none` 保证地图稳定；
  - `z`：近场 1.5–5 m 的高度残差**中值**更新 z（对陡丘/墙体鲁棒，适合上下坡，但需外部高程基准防漂）；
  - `4dof`：`(x,y,z,yaw)` Gauss-Newton，紧限幅（每帧 ±0.06 m / ±0.02 rad），仅供小范围校正与单元测试。
- **插入**：最新观测覆盖同格（不做长期均值，避免 z 漂移造成拖影）；`R=15 m`、`window=20 s` 之外的格子被 `prune()` 删除。
- **A3D 输入**：`extract(pose, r_max+1)` 把 R 内的融合表面转回车体系；`use_map_for_a3d:=false` 可回退单帧对比。

**效果**：单帧在 5–8 m 的环状空隙被填成 0.15 m 网格；机器人转向后，后向/侧向的历史点补进当前视图。当前小模型实测有效 cell 达到 280/280（N=40×7）。

![局部地图与单帧对比](a3d_local_map_fusion.png)

图 3：左为当前单帧（径向放射状稀疏），右为融合局部地图（0.15 m 网格，盲区/环间空隙被历史帧补满）；图为旧大模型，当前参数见 §0.0。

### 11.3 DBSCAN 遮挡过滤（图 4）

- 对每个扇区的 `(lateral, radial)` 投影做 DBSCAN：`eps=0.35 m`、`min_samples=3`；
- 簇按最大 radial 排序，计算相邻簇前向间隙 `Δr = r_min(next) − r_max(current)`；`Δr>0.40 m` 视为遮挡/断崖，截断该簇及其以远；
- 噪声点只保留在已保留簇的最大半径以内；
- 单帧稀疏时该模块不可用（环间距 > eps），因此 **DBSCAN 跑在融合地图上**；`dbscan_enabled:=false` 可关闭。

实测（`a3d_occlusion.sdf`，矮墙 + 浅台阶）：扇区 2（36°）在 1.7–4.5 m 保留，6.4–8.0 m 因 1.8 m 阴影被丢弃（12 点）；图 4 左图红圈为被丢弃点。

![DBSCAN 前后极坐标对比](a3d_dbscan_occlusion.png)

图 4：DBSCAN 前/后极坐标对比（同一融合帧，红圈=被丢弃；颜色=扇区）。

### 11.4 TFSF 辐射状分块吸引力热力图（图 5）

- 每个 `(sector i, cell k)` 画成一段环形柱：`θ=α_i`、`width=2π/N`、`bottom=r_min+k·L_cell`、`height=L_cell`；
- 颜色 = `λ_i · TI(i,k)`（转向加权后的吸引力密度），色标 0–0.9；
- 黑色边框 + 白色虚线同心圆 = **cell 分块边界**；径向白线 = 扇区边界；
- 叠加品红箭头（合力 `θ_R`）、绿色虚线（目标方位）；右图为 1D TFSH/VFH 直方图 `h_i` 与 `λ_i`。

![TFSF 辐射热力图](a3d_tfsf_heatmap.png)

图 5：N=20 × M=7 的辐射状吸引力热力图（**历史图**；当前为 N=24、M=5、sigmoid），分块边界可见；右图为 TFSH 与转向因子。

### 11.5 地形点云分块 SVD（图 6）

- 从单帧/地图 cell 中自动挑三类：平坦（|pitch| 小）、缓坡（7–30°）、阻挡（高差/坡度超限）；
- 每格画原始点（颜色=z）+ SVD 拟合平面（由两个面内基向量张成，垂直面也能画）+ 法向箭头；
- 标题给出 `pitch/roll/TI/n`，用于核对 SVD 与稳定性约束。

![SVD 分块拟合](a3d_svd_cells.png)

图 6：cell 原始点、SVD 拟合平面与法向；左/中为可通行，右为阻挡（TI=0）。

> 说明：SVD 图默认取**单帧** cell（`--cell-source scan`），用于展示原始几何；融合地图的 cell 已被网格化/配准，更适合看场的热力图。

### 11.6 融合地图版主场景结果（图 7）

`a3d_course.sdf`，R=15 m / 20 s 窗口 / DBSCAN 开：

- 路径 25.3 m，143 s（**114 s 到达**），终点误差 **1.48 m**，v_R 0.06–0.80；
- 轨迹仍先向南绕丘（最低 y≈−6.5）再折返；
- 单帧处理 40–70 ms（地图提取 + DBSCAN + SVD），10 Hz 有余量。

![融合地图版主场景](a3d_course_map_result.png)

图 7：融合地图版轨迹、V/v_R 曲线与 TFSH 快照。

### 11.7 参数（V1.1 新增）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `map_enabled` | true | 启用局部地图 |
| `use_map_for_a3d` | true | A3D 用融合点云；false 回退单帧 |
| `map_res` | 0.15 m | 高程网格分辨率（小底盘） |
| `map_half_extent` | 60 m | 固定数组半宽（需大于 R + 行程） |
| `map_radius` R | 15 m | 只保留机器人 R 内 |
| `map_window` | 20 s | 只保留最近 20 s 的格子 |
| `icp_mode` | none | none / z / 4dof |
| `min_point_range` | 0.9 m | 丢弃机器人自身近距点，避免自遮挡被建图 |
| `max_point_range` | 12 m | 单帧入库范围 |
| `dbscan_enabled` | true | 融合图上的遮挡过滤 |
| `dbscan_eps` | 0.35 m | 扇区投影邻域 |
| `dbscan_min_samples` | 3 | 核心点邻域点数 |
| `gap_threshold` | 0.40 m | 前向截断阈值 |
| `debug_dir` | '' | 设置后每 `dump_every` 帧写 `snapshot_*.pkl` 与 `params.json` |
| `dump_every` | 60 | 快照间隔（帧） |

完整参数落盘见 **[a3d_params_snapshot.json](a3d_params_snapshot.json)**（节点启动时写入 `debug_dir/params.json`，此处为实测运行的副本）。

### 11.8 复现命令

```bash
# 融合地图版主场景
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf spawn_z:=1.3 goal_x:=22 goal_y:=0 v_max:=0.6 \
  log_csv:=$HOME/.ros/a3d_course_map.csv

# 遮挡场景 + 快照（用于 DBSCAN 图）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_occlusion.sdf spawn_z:=0.6 goal_x:=22 goal_y:=0 \
  debug_dir:=$HOME/.ros/a3d_debug dump_every:=40

# 三张过程图 + 地图对比（对快照）
ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --out-prefix docs/a3d --which all
# 指定单帧/地图作为 SVD cell 来源
ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --which svd --cell-source scan --out-prefix docs/a3d_svd

# 轨迹图
ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_course_map.csv \
  --heightmap src/ugv_gazebo/worlds/heightmap_a3d.png --goal 22 0 \
  --out docs/a3d_course_map_result.png
```

单帧回退：

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  use_map_for_a3d:=false dbscan_enabled:=false
```

---

## 12. 实测记录与文件清单（V1.1）

| 项 | 单帧 A3D（V1.0） | 融合地图 A3D（V1.1） |
| --- | --- | --- |
| 有效 cell | ~40/140 | 70–100/140 |
| 有数据扇区 | 12–17 | 17–20（转向后补齐） |
| 主场景（旧大模型） | 26.1 m / 118 s 到达 / 1.48 m | 25.3 m / 114 s 到达 / 1.48 m |
| 陷阱场景 | 2.4 m 后 v_R=0.034 停住 | 仍为 A3D 固有；未改变 |
| DBSCAN | 未启用 | 遮挡阴影 1.8 m，丢 12 点 |
| 单帧耗时 | 25–45 ms | 40–70 ms |

新增文件：

| 文件 | 说明 |
| --- | --- |
| `src/a3d_nav/a3d_nav/local_map.py` | 2.5D 局部地图、预测、高度 ICP、滚动裁剪 |
| `src/a3d_nav/a3d_nav/plot_debug.py` | DBSCAN/TFSF/SVD/地图对比四张图 |
| `src/ugv_gazebo/worlds/a3d_occlusion.sdf` | 遮挡演示场景（矮墙 + 浅台阶） |
| `docs/a3d_local_map_fusion.png` | 单帧 vs 融合地图 |
| `docs/a3d_dbscan_occlusion.png` | DBSCAN 前后极坐标 |
| `docs/a3d_tfsf_heatmap.png` | 辐射分块吸引力热力图 |
| `docs/a3d_svd_cells.png` | cell 点云 + SVD 平面 |
| `docs/a3d_course_map_result.png` | 融合地图版主场景轨迹 |
| `docs/a3d_params_snapshot.json` | 参数落盘 |


---

## 13. 下位机动作接口适配（2026-11-06）

真实下位机是 STM32F407 + Hiwonder RRC，UART1 115200 8N1 只接受动作级 ASCII：
`F/B/L/R/S`，`L/R` 为相对本次动作起点的 yaw，转向由板载 QMI8658（约 30 Hz）闭环。
它不是连续 `v,ω` 执行器，因此新增：

- `drive_mode: angle`（默认）：A3D 发布 `/a3d/motion_setpoint`（v, ω）；
- `lower_bridge`：把 setpoint 累积成小步 `F,<mm>` / `L/R,<deg>`；默认等
  `DONE` 再发下一条（`wait_for_done: true`），也可 30 Hz 连续打断；
- `lower_emulator`：Gazebo 侧复现同一动作协议（30 Hz yaw、1° 容差、
  0.12–0.8 rad/s、15 s 超时、新指令打断），用于在没有实车时验证上位机；
- `drive_mode: velocity` 保留原 `/cmd_vel` 直连 Gazebo 的路径，作对照；
- 启动时 bridge 先 `L,90`×4 原地转 360°，A3D 在 `SPINUP` 状态继续建图，收到
  `/a3d/startup_spin_done` 后再导航；实测旋转后有效 cell 达到 **280/280**，
  6 m 目标约 **100 s** 到达（含约 30 s 旋转，终点 0.46 m）；`V` 直控模式约 69 s 到达 0.39 m。
- 注意：Gazebo 履带 `/odom` 在长时间原地旋转后 yaw 会漂，A3D 已改为
  `use_odom_twist`（IMU yaw + body twist 积分位置），不直接使用 odom pose。

关键参数：`v_max=0.28`（右履带 1.9 rps×π×50 mm≈0.298 m/s 上限内）、
`lower_rate=30`、`turn_min/max=2/6°`、`forward_min/max=15/50 mm`。
实测 6 m 目标动作模式约 100 s 到达（含约 30 s 启动自转）、0.46 m；V 直控约 69 s、0.39 m；280/280 cell 有效；
A3D 单帧 28.9 ms（N=24，20 Hz）；动作级串行
导致平均速度约 0.08–0.1 m/s，这是协议限制，不是 A3D 失效。
详见 `docs/LOWER_INTEGRATION.md`。


---

## 14. 多地形长距离实验（2026-11）

> 2026-11-08 最新四场景（N=24、r_max=6、sigmoid、V 直控）及中途极坐标/SLAM/CELL/3D
> 路径图见 `docs/thesis/latest/README.md`；本节表格为 2026-11-06 的旧配置留档。


在三张 160 m × 160 m 高度图上跑了 27–32 m 的 A3D 导航，完整数据与图像见
`docs/thesis/README.md`。运行使用 Gazebo 连续速度模式，以隔离规划器与下位机动作量化。

| 地形 | 路径 | 时间 | 终点误差 | 到达(0.5 m) | 说明 |
| --- | ---: | ---: | ---: | :---: | --- |
| Rolling hills | 27.03 m | 181.4 s | 1.558 m | 否 | 目标前侧向丘体导致 A3D 合力塌缩局部极小 |
| Valley corridor | 31.68 m | 180.4 s | 0.422 m | 是 | 两侧长脊形成走廊，A3D 沿中间通过 |
| Slalom hills | 31.04 m | 181.5 s | 0.459 m | 是 | 交替丘体，路径绕行 31 m |

三组平均速度 0.149–0.176 m/s；`v_R` 均值 0.21–0.60。Rolling 的失败是 A3D 基线
局部极小（θ≈+141°、v_R≈0.03），可作为 A3D-E 的对照，不是跟踪/仿真失败。

地形高度图与 world：
`src/ugv_gazebo/worlds/{heightmap_rolling,heightmap_valley,heightmap_slalom}.png`、
`{a3d_rolling,a3d_valley,a3d_slalom}.sdf`。
每张图在 (70,70) 加了一个远峰，用于规避 Gazebo/DART heightmap 在低最大高度下
无法生成碰撞面的问题；远峰不在 35 m 内的导航区域。


---

## 15. 行走策略对比：actions vs 直接履带速度（2026-11-08）

> 用户随后指定 Gazebo 仿真**优先 direct V**；下面的平顺性结论保留作对照，
> `control_mode` 默认已改为 `direct`。


最新下位机新增 `V,<l>,<r>` 直控后，做了同一 6 m 场景的对比（N=24、r_max=6 m、
sigmoid λ、v_max=0.28，均不启动自转）：

| 指标 | actions（F/L/R） | direct（V 30 Hz） |
| --- | ---: | ---: |
| 完成时间 | 81.2 s | **42.1 s** |
| 终点误差 | 0.80 m | **0.44 m** |
| 速度标准差 | 0.079 | **0.068** |
| 加速度 RMS | **0.052** | 0.077 |
| Jerk RMS | **0.39** | 0.82 |
| 偏航角速度 RMS | **2.8 °/s** | 8.6 °/s |
| 偏航角加速度 RMS | **14.6 °/s²** | 17.7 °/s² |

按平顺性优先，默认采用 **actions**；`control_mode:=direct` 保留为高速/高终点精度选项。
数据与图：`docs/thesis/smoothness/README.md`。


---

## 16. 路径可通行硬门控（2026-11-08）

针对第四场景“机器人强行爬上陡山”的问题，在 A3D 势场之前增加硬门控：

1. 从 15 m / 100 ms 的局部 SSLAM 图提取机器人周围 6 m 点云（每周期一次）；
2. N=24 条 path，宽 0.57 m = 3×190 mm；第 0 条严格沿当前车头 0°，每 15° 一条；
3. 每条 path 分 M=5 个径向 cell；cell 的 SVD pitch/roll 在重力水平化点云上计算，
   是**相对重力的绝对坡度**（不是相对车体姿态）；
4. `flatness = cos(pitch)·cos(roll)`；path 的平整度 = **截断后**可用 cell 的平均值；
   任一 cell 超限时从该 cell 起截断到远端，近端仍参与；
5. 候选条件：至少 2 个有效 cell、`flatness ≥ 0.92`（roll=0 时≈23°）；最近 cell 严格门控默认关闭；
   陡坡/高台边缘/被遮挡的 path 直接剔除；
6. 只对候选 path 计算 `λ_i·h_i²·cos²(Δψ_goal)`（目标对齐项），选最大者；无候选则 `v_ratio=0` 停车；
7. `goal_envelope=0`（不再把选中的 path 再裁剪到目标包络，否则会指向非候选路径）。

验证：25° 合成坡的 `flatness≈0.906 < 0.92`，候选为 0；平地/15° 坡可通过；
门控+目标对齐后 6 m course 直控约 54.2 s、终点 0.46 m。该门控会牺牲少量通过性，但能阻止
“强行爬陡坡”。

---

## 17. 20 Hz 控制频率（2026-11-08）

- 雷达 10 Hz 回调只做 TF/IMU 水平化、15 m SSLAM 插入、6 m 点云缓存；
- `control_rate_hz=20` 定时器复用最近 6 m 点云，规划与控制 20 Hz；
- `a3d_voxel=0.20 m` 每帧一次降采样，定时器复用；
- 保留 DBSCAN、N=24、r_max=6、sigmoid、flatness=0.92、direct V；
- slalom 28 m：**0.442 m 到达**，28.22 m / 220.1 s；控制频率中位数 **20.00 Hz**；
- A3D 单帧中位数 **28.9 ms**，P95 **40.4 ms**（优化前 42–56 ms）；
- 图与数据见 `docs/thesis/freq20/README.md`。

## 附录 A：文件地图

| 文件 | 作用 |
| --- | --- |
| `src/a3d_nav/a3d_nav/a3d_core.py` | 七模块中的 1、3–7（纯算法） |
| `src/a3d_nav/a3d_nav/a3d_node.py` | ROS 封装、TF/IMU 水平化、控制、marker、CSV |
| `src/a3d_nav/launch/a3d_demo.launch.py` | 仿真 + A3D 节点 + RViz |
| `src/a3d_nav/config/a3d_params.yaml` | 全部参数 |
| `src/ugv_gazebo/worlds/a3d_course.sdf` | 主场景（偏置陡丘） |
| `src/ugv_gazebo/worlds/a3d_trap.sdf` | 陷阱对照（正对陡丘） |
| `src/ugv_gazebo/worlds/heightmap_a3d.png` / `heightmap_trap.png` | 对应高度图 |
| `src/ugv_gazebo/scripts/gen_heightmap.py` | 高度图生成（`--flat-base --hill x y h sigma`） |
| `docs/a3d_course_result.png` / `a3d_trap_result.png` | 结果图 |

## 附录 B：主要参数的计算

- `N=20`（原文实验值），`θ=18°`；`R_w=0.70 m`、`R_l=1.0 m`。
- 近场可见距离：`h/tan(7°+pitch) = 0.70/tan(27°) ≈ 1.37 m`（pitch=20°）。
- 远处地面环间隔：第 k 条下视光束与地面交点 `d_k = h/tan(ε_k)`；32 线、1.84° 间隔，5 m 后环间距迅速增大，故 `r_max=8 m`。
- 平地 cell 有效点数：0.7 m 宽走廊在 3–8 m 每条环约 6–20 点，每个 1 m cell 含 1–3 条环 → 20–100 点，满足 SVD。
- 单帧耗时：25–38 ms（140 cell，部分 cell 无点）。

## 附录 C：参考

1. W. M. D. Gunathilaka et al., “Agoraphilic-3D: A Novel Algorithm for Robot Path Planning in Mapless Uneven Terrains,” *IEEE Access*, vol. 13, pp. 193802–193819, 2025. DOI: 10.1109/ACCESS.2025.3631081.
2. 开题报告 V1.0.1 / 分阶段执行计划书 V1.0 / 《A3D-E 项目要点缓存 V1.0》.
3. Khatib 1986 APF；Koren & Borenstein 1991（局部极小/GNRON）；Ibrahim & McFetridge 2001（Agoraphilic）.

---

## 18. A3D-E 脱困扩展（V1.0 原型）

A3D-E 在 A3D 的 `evaluate_planning` hook 上接入，A3D 基线保持独立：

- D1 合力塌缩 / D2 位置停滞 / D3 航向振荡 / D4 前向 h 塌缩；
- 虚拟扇区候选 `h_i>=0.20`，SA 能量含 h、目标对齐、失败记忆、稳定性裕度；
- ESCAPE 退出/重规划/120 s ABORT；
- 文件：`a3d_e_core.py`、`a3d_e_node.py`、`a3d_e_params.yaml`、`a3d_e_demo.launch.py`；
- 单元测试与运行说明见 **[A3D_E.md](A3D_E.md)**。

当前 `a3d_trap.sdf` smoke 已验证 D4/D3 触发、ESCAPE 状态与虚拟扇区落盘；陡丘
场景的完整绕行仍需 E2 参数/场景标定。
