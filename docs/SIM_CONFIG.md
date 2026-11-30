# UGV / Gazebo / A3D / A3D-E 仿真配置总表

> **V2 提示（2026-11-30）**：定位/局部图已改为 FAST-LIO2（`/lio/odometry` +
> `/lio/local_map`），本文第 5 节（局部 SLAM/地图）、6.5 节（看门狗）与第 9 节
> 的 `odom_topic`/`use_odom_twist`/`icp_mode` 描述属于 V1.x 历史。当前配置以
> **[A3DE_FASTLIO_MIGRATION.md](A3DE_FASTLIO_MIGRATION.md)** 与
> `src/fast_lio/config/lio_sim.yaml` 为准；A3D 算法参数（N/M/r_min/r_max/λ/
> flatness/DBSCAN）未变。

> 适用代码：A3D 基线对齐 `7f0dfff`；A3D-E 为独立扩展层（`a3d_e_node`）。
> 本文所有数值直接取自当前 `ugv.urdf.xacro`、`a3d_params.yaml`、
> `a3d_e_params.yaml`、`ugv_bridge.yaml`、`lower_bridge.py`、`lower_emulator.py`
> 和 `a3d_core.py`，不是历史大模型参数。

---

## 1. 文件索引

| 类别 | 文件 |
|---|---|
| 车体/传感器 | `src/ugv_description/urdf/ugv.urdf.xacro` |
| 世界/物理 | `src/ugv_gazebo/worlds/*.sdf`，`src/ugv_gazebo/launch/sim.launch.py` |
| ROS-Gazebo 桥 | `src/ugv_gazebo/config/ugv_bridge.yaml` |
| A3D 参数 | `src/a3d_nav/config/a3d_params.yaml` |
| A3D-E 参数 | `src/a3d_nav/config/a3d_e_params.yaml` |
| A3D/A3D-E 算法 | `src/a3d_nav/a3d_nav/a3d_core.py`、`a3d_e_core.py` |
| 下位机桥/仿真器 | `src/a3d_nav/a3d_nav/lower_bridge.py`、`lower_emulator.py` |

---

## 2. 底盘与车体模型

### 2.1 几何与质量

| 项 | 值 | 来源/说明 |
|---|---:|---|
| 车体长 × 宽 × 高 | **280 × 190 × 100 mm** | URDF：`body_l/body_w/body_h` |
| 履带中心距 | **150 mm** | `track_y=0.075`，`tracks_separation=0.15` |
| 单条履带总长 | 280 mm | `track_l` |
| 单条履带接地长度 | **130 mm** | `track_contact_l`；碰撞体长度 |
| 单条履带宽度 | 40 mm | `track_w` |
| 驱动轮半径 | **25 mm**（直径 50 mm） | `track_r` |
| 整车接地宽 | 约 **190 mm** | 两条履带外缘 |
| 车体质量 | 1.20 kg | `base_link` |
| 单条履带质量 | 0.25 kg × 2 | `left_track/right_track` |
| 传感器质量 | 约 0.14 kg | 雷达 0.10 + IMU 0.01 + GNSS 0.03 |
| 总质量 | **约 1.84 kg** | URDF 估算；实车待称重 |
| `base_link` 离地高度 | 0.09 m | `base_z` |
| 雷达光学中心离地 | **0.195 m** | `base_z 0.09 + lidar_z 0.105` |
| 雷达安装前倾 | **5°**（0.0872665 rad） | `lidar_pitch`；绕 base y 轴 |
| 雷达 x 偏移 | +0.02 m | `livox_joint` |

> 质量、惯量和 100 mm 车高是当前仿真估算值；车宽/车长、履带中心距、轮径、
> 接地长度和雷达高度来自实车测量/下位机报告。

### 2.2 履带驱动与限幅

| 项 | 左履带 | 右履带 |
|---|---:|---:|
| 软件命令上限 | ±3.000 rps | ±3.000 rps |
| 空载实测饱和 | +2.15 / −2.12 rps | +2.02 / −2.04 rps |
| 建议使用上限 | **2.0 rps** | **1.9 rps** |
| 仿真 TrackController 限幅 | **±0.31416 m/s** | **±0.29845 m/s** |
| 建议最小可靠速度 | 0.10 rps ≈ 0.0157 m/s | 0.10 rps |
| 物理最大线速度（3 rps 理论） | 0.471 m/s | 0.471 m/s |
| PWM | 200 Hz，±1000 | 同左 |
| 速度环 | 10 ms | 同左 |

- 仿真里保留左右饱和差约 5–7%；`TrackedVehicle` 的
  `tracks_separation=0.15`、`steering_efficiency=1.0`（2026-11-17 标定：0.5 会使实际偏航率
变成指令的 2 倍，改为 1.0 后指令与实际 1:1）。
- A3D 的 `v_max=0.28 m/s` 低于右履带 0.298 m/s 上限，留约 6% 余量。

---

## 3. 传感器与接口

### 3.1 Livox Mid-360（仿真等效）

| 项 | 值 |
|---|---:|
| 类型 | `gpu_lidar`（非重复扫描特性未建模） |
| 水平视场 | 360°，640 samples |
| 垂直视场 | **−7° ~ +52°**，32 samples |
| 更新率 | **10 Hz** |
| 距离 | 0.10–40.0 m，分辨率 0.01 m |
| 安装 | 195 mm 高，前倾 5°，x=+0.02 m |
| 输出 | Gazebo `/livox/lidar/points` → ROS `/livox/lidar/points_raw` |

`livox_clean` 删除 inf/NaN 后发布 `/livox/lidar/points`；A3D 订阅后者。

### 3.2 IMU

| 项 | 值 |
|---|---:|
| 类型/位置 | Mid-360 内置 IMU，`imu_link` 与雷达同高 |
| 更新率 | **200 Hz** |
| 陀螺噪声 stddev | 0.0015 rad/s（三轴） |
| 加速度噪声 stddev | 0.03 m/s²（三轴） |
| 用途 | 点云重力水平化、yaw 估计、`/odom.twist` 积分 |

### 3.3 GNSS

| 项 | 值 |
|---|---:|
| 类型 | `navsat`，10 Hz |
| 水平噪声 | 0.000008°（约 0.9 m） |
| 垂直噪声 | 1.5 m |
| 当前 A3D 用法 | 仅桥接；目标由 launch 的 `goal_x/goal_y` 给定，A3D 只用目标方位角 |

### 3.4 ROS 话题

| 话题 | 方向/类型 | 说明 |
|---|---|---|
| `/clock` | GZ→ROS | 仿真时间 |
| `/livox/lidar/points` | GZ→ROS `PointCloud2` | 清理后的点云 |
| `/livox/imu` | GZ→ROS `Imu` | 200 Hz |
| `/gnss/fix` | GZ→ROS `NavSatFix` | 10 Hz |
| `/odom` | GZ→ROS `Odometry` | 履带里程计 |
| `/cmd_vel` | ROS→GZ `Twist` | velocity 模式/仿真器 |
| `/a3d/motion_setpoint` | ROS `Twist` | A3D → lower_bridge |
| `/a3d/status` | ROS `String` JSON | A3D 状态 |
| `/a3d_e/status` | ROS `String` JSON | A3D-E 状态/虚拟扇区/失败记忆 |
| `/lower/cmd`、`/lower/reply` | ROS `String` | 仿真下位机 ASCII |
| `/a3d/startup_spin_done` | ROS `Bool` | bridge → A3D，latched |

### 3.5 下位机 UART / 协议

| 项 | 值 |
|---|---|
| 物理口 | UART1，Type-C USB-TTL |
| 参数 | **115200 8N1，无流控** |
| 行结束 | `\n` 或 `\r\n` |
| 命令 | `F`/`F,mm`、`B`/`B,mm`、`L,deg`、`R,deg`、`S`、`?`、`T`、`V,l,r` |
| `V` 单位 | 左右履带 **rps**，前进为正 |
| 回复 | `READY`、`OK ...`、`DONE ...`、`TELEM ...`、`STATUS ...`、`ERR` |
| 直接速度超时 | 60 s 无新 `V` 自动停车 |
| 仿真 bridge 默认 | `control_mode=direct`，30 Hz 发 `V`；心跳 0.2 s |
| 动作模式 | `control_mode=actions`，小步 `F/L/R`，等待 DONE |
| setpoint 超时 | 0.5 s 无新 setpoint → `S` |
| 启动自转 | 默认 360°，`L,90`×4（launch 覆盖 chunk=90°） |

真实下位机固件、`V/T` 细节和左右限幅见
`docs/LOWER_INTEGRATION.md`、`HOST_UART.md`。

### 3.6 下位机桥/仿真器内部参数

| 参数 | 值 | 归属 |
|---|---:|---|
| `lower_bridge.rate_hz` | 20 Hz（launch `lower_rate=30 Hz`） | bridge 主循环 |
| `setpoint_timeout` | 0.5 s | setpoint 丢失 → `S` |
| `command_timeout` | 6.0 s | 等待 DONE 的超时 |
| `turn_min_deg/turn_max_deg` | 2°/5°（launch 6°） | actions 小步转向 |
| `forward_min_mm/forward_max_mm` | 15/50 mm | actions 小步直行 |
| `control_mode` | direct | `V` 直控；actions 备选 |
| `max_rps_left/right` | 2.0/1.9 | 直控限幅 |
| `wheel_radius/track_gauge` | 0.025/0.15 m | rps ↔ m/s |
| `startup_spin_deg/chunk` | 360°/90° | L,90 ×4 |
| `lower_emulator.rate_hz` | 50 Hz | 仿真下位机输入轮询 |
| `forward_speed` | 0.30 m/s | `F` 动作速度 |
| `turn_kp` / `turn_max_rate` / `turn_min_rate` | 2.0 / 0.8 / 0.12 rad/s | 转向 P |
| `turn_tol_deg/turn_timeout` | 1.0°/15 s | 转向完成 |
| `yaw_rate_hz` | 30 Hz | 仿真 yaw 积分 |
| `direct_timeout` | 60 s | `V` 超时停车 |

---

## 4. Gazebo 运行配置

| 项 | 值 |
|---|---|
| 物理引擎 | DART + Bullet collision |
| 步长 | 0.002 s |
| 雷达渲染 | Ogre2，离屏；见下方 headless |
| 默认 spawn | `spawn_z=0.65`（concave 任务使用 **2.75**） |
| 默认世界 | `terrain.sdf`；任务指定 `a3d_course/rolling/valley/slalom/concave.sdf` |
| headless | **`headless:=true` → `gz sim -s`（server-only，无 Gazebo GUI）** |
| RViz | `rviz:=false`；需要时单独开 |

**headless 约定（2026-11-10 修正）**：不要加 `--headless-rendering`。本机
Ogre2/EGL 会报 `OpenGL 3.3 is not supported`；`gz sim -s` 通过现有 X/GLX
创建离屏传感器上下文，课程探针已正常输出 A3D 数据。它不是 GUI 模式。

推荐命令：

```bash
ros2 launch a3d_nav a3d_demo.launch.py \
  headless:=true rviz:=false world:=a3d_course.sdf \
  goal_x:=22 goal_y:=0 v_max:=0.28 spawn_z:=0.65 \
  drive_mode:=angle control_mode:=direct \
  startup_spin:=false startup_spin_deg:=0.0
```

---

## 5. 局部 SLAM / 地图

| 项 | 值 | 说明 |
|---|---:|---|
| `map_enabled` | true | 2.5D 栅格 |
| `use_map_for_a3d` | true | A3D 用融合点云 |
| `map_res` | **0.15 m** | 栅格 |
| `map_radius` | **15 m** | 局部 SLAM 半径，A3D 不改变 |
| `map_half_extent` | 60 m | 栅格数组半边长 |
| `map_window_mode` | **distance** | 保留窗口：`distance` / `ticks` / `time` |
| `map_window_dist` | **10 m** | 里程计移动距离窗口；静止不清图 |
| `map_window_ticks` | 400 | `ticks` 模式的帧数 |
| `map_window` | 40 s | 仅 `time` 模式使用 |
| `icp_mode` | `none` | 固定 z；可选 z/4dof |
| `icp_iters` | 6 | 启用 ICP 时 |
| A3D 取点半径 | `r_max + 1 = 7 m` | 从 15 m 图中取 6 m 势场 + 1 m 余量 |
| `max_point_range` | 12 m | 单帧预处理 |
| `min_point_range` | 0.5 m | 单帧预处理 |
| `a3d_voxel` | **0.20 m** | 每帧一次，20 Hz 复用 |
| `control_rate_hz` | **20 Hz** | 与 10 Hz 雷达解耦 |
| `/odom` 位姿 | IMU yaw + body twist 积分 | `use_odom_twist=true` |

局部 SLAM 负责 15 m 历史地图；A3D 只取机器人周围 6 m，控制 20 Hz。

---

## 6. A3D 算法配置

### 6.1 SS-Map

| 参数 | 值 | 说明 |
|---|---:|---|
| `n_sectors` | **24** | 15°/条 |
| `robot_width` / path 宽 `W` | **0.57 m** | 3 × 190 mm 车宽 |
| `robot_length` | 0.28 m | |
| `r_min` | **1.0 m** | 近场；5° 下视近地约 0.92 m |
| `r_max` | **6.0 m** | A3D 势场半径 |
| `cell_size` | **1.0 m** | 径向 cell 长度 |
| 径向 cell 数 `M` | **5** | `ceil((6−1)/1)` |
| 扇区 0° | 车头 +x | 第 0 条 path 严格直行 |
| 总 cell 数 | 24 × 5 = **120** | |

### 6.2 SVD 拟合与 pitch/roll（关键）

对每个 path `i`、径向 cell `k`：

1. 取出落在这条走廊、这个径向 cell 内的点（已用 IMU 做重力水平化）；
2. 对 cell 点集去中值/3MAD 野值，构造协方差并 SVD；
3. 最小奇异向量为 cell 平面法向
   \(\eta=(\eta_x,\eta_y,\eta_z)\)，坐标轴为 **横向 x、径向 y、重力方向 z**；
4. 方向性倾角（论文式 (7)）：

\[
\text{pitch}_{i,k}=\operatorname{atan2}(-\eta_y,\eta_z),\qquad
\text{roll}_{i,k}=\operatorname{atan2}(-\eta_x,\eta_z)
\]

**这是相对重力水平面的绝对坡度**，不是相对车体当前姿态：点云在进入
A3D 前已由 IMU 变换到水平基座系。
符号约定：`pitch>0` 表示沿 path 前进方向**上坡/仰角**（+10° 上限），
`pitch<0` 表示**下坡/俯角**（−12° 下限，仰角 +20°）；`roll` 为侧向坡度（±10°）。

cell 不可通行条件：

- 点数 `< min_points=6`；
- 点云 z 跨度 `> max_cell_height_range=0.45 m`（垂直面/陡坎）；
- `pitch > +20°` 或 `pitch < −12°`；
- `roll < −10°` 或 `roll > +10°`。

**path 级截断**：找到该 path 上第一个有效但 `TI=0` 的 cell
（坡度/高度超限），从该 cell 开始到更远的 cell 全部不再计入
`h_i`、flatness 和吸引力；该 cell 之前仍可使用。截断后有效 cell 少于 2 个
才不候选。

### 6.3 TFSI / TFSH / 空间吸引力

稳定性阈值：

| 参数 | 值 |
|---|---:|
| `r_pitch_up_deg` | **+20°**（仰角/上坡） |
| `r_pitch_down_deg` | **12°**（俯角/下坡绝对值） |
| `r_roll_deg` | **10°**（roll ∈ [−10°, +10°]） |
| `max_cell_height_range` | 0.45 m |
| `min_points` | 6 |
| `h_mode` | `valid_mean` |

cell 地形自由空间指数：

\[
PI_{i,k}=
\begin{cases}
1-\dfrac{\text{pitch}_{i,k}}{R_{pitch}^{up}},&0\le\text{pitch}\le R_{pitch}^{up}\\[4pt]
1-\dfrac{|\text{pitch}_{i,k}|}{R_{pitch}^{down}},&-R_{pitch}^{down}\le\text{pitch}<0\\[4pt]
0,&\text{otherwise}
\end{cases}
\]

\[
RI_{i,k}=
\begin{cases}
1-\dfrac{|\text{roll}_{i,k}|}{R_{roll}},&|\text{roll}|\le R_{roll}\\[4pt]
0,&\text{otherwise}
\end{cases},
\qquad TI_{i,k}=PI_{i,k}RI_{i,k}
\]

这里 `R_pitch_up=20°`、`R_pitch_down=12°`、`R_roll=10°`（实车稳定域）。

扇区自由空间系数（至少 2 个有效 cell 才计算）：

\[
h_i=\frac{1}{|\mathcal{V}_i|}\sum_{k\in\mathcal{V}_i} TI_{i,k}
\]

其中 \(\mathcal{V}_i\) 是该 path 中有足够点的 cell 集合；无 2 个有效 cell 时
\(h_i=0\)。

### 6.4 转向因子与 path 选择

转向因子使用 sigmoid（N=24）：

\[
d_i=\min(|i-i_{goal}|,N-|i-i_{goal}|)
\]

\[
w_i=\frac{1/(1+e^{k(d_i-d_0)})}{1/(1+e^{-kd_0})},\quad
\lambda_i=\lambda_{\min}+(\lambda_{\max}-\lambda_{\min})w_i
\]

| 参数 | 值 |
|---|---:|
| `steering_mode` | sigmoid |
| `lambda_min` / `lambda_max` | **0.20 / 2.00** |
| `sigmoid_k` | 1.2 |
| `sigmoid_center_frac` | 0.06（N=24 时 \(d_0≈1.44\) cell） |

典型 λ：目标 2.00、偏 1 cell 1.53、偏 2 cell 0.92、偏 3 cell 0.48、
对面 0.20。

**路径硬门控**：

\[
\text{flatness}_{i,k}=\cos(\text{pitch}_{i,k})\cos(\text{roll}_{i,k})
\]

\[
\text{flatness}_i=\frac{1}{|\mathcal{V}_i|}\sum_{k\in\mathcal{V}_i}\text{flatness}_{i,k}
\]

| 参数 | 值 |
|---|---:|
| `flatness_threshold` | **0.92**（20°/12°/10° 包络下，最不利角点 cos20°·cos10°≈0.925，取 0.92 保留整包络） |
| `min_path_cells` | 2 |
| `require_near_cell` | **false**（近场严格门控在稀疏/DBSCAN 下会误停） |

候选 path：**截断后**至少 2 个可用 cell、平均 flatness ≥0.92。超出阈值的
cell 及其以远不参与 h/flatness/吸引力计算；近端可用时 path 仍可候选，机器人
可以走到障碍前再停。

候选 path 的空间吸引力：

\[
A_i=\lambda_i\,h_i^2\,\cos^2(\beta_i-\beta_G)
\]

- `h_i²`：地形可通行性非线性增强；
- `cos²`：目标方向对齐；反向 path 为 0；
- 取候选集中 \(A_i\) 最大的 path：
  \(\theta_R=\beta_{best}\)，\(v_R=h_{best}\)，控制速度
  \(V=v_{max}v_R\)；
- 无候选：`v_ratio=0`，停车。

调试用的合力仍保留：

\[
F_R=\sum_{i\in\text{candidate}}\lambda_i h_i^2 u_i
\]

但当前控制器使用 **best path** 的角度/速度，不是直接使用 \(F_R\) 的方向。

| 参数 | 值 |
|---|---:|
| `v_max` | **0.28 m/s** |
| `v_min` | 0.18 m/s |
| `yaw_gain` | 1.6 |
| `max_yaw_rate` | 0.8 rad/s |
| `lookahead` | 1.0 m |
| `turn_in_place_angle` | 1.1 rad |
| `theta_lpf` | 0.6 |
| `goal_envelope` | **0.0**（关闭；避免把已选 path 再裁剪到非候选方向） |
| `goal_tolerance` | 0.5 m |
| `deadlock_v_ratio` | 0.005 |

### 6.5 导航失效看门狗（A3D 基线）

A3D 节点在 NAVIGATE 期间监视无进展/原地振荡；触发后进入 **FAILED**，发布零速度并
停止导航（Gazebo/节点仍存活，CSV 和状态保留）。A3D-E 节点设置
`failure_watchdog=false`，改用 D1–D4/ESCAPE。

| 参数 | 默认 | 说明 |
|---|---:|---|
| `failure_watchdog` | true | A3D 基线；A3D-E 为 false |
| `failure_grace` | 5 s | 导航开始后的宽限 |
| `failure_window` | 10 s | 位移/振荡窗口 |
| `failure_displacement` | 0.5 m | 窗口内位移小于此判卡住 |
| `failure_v_ratio` | 0.005 | 规划速度比阈值 |
| `failure_hold` | 10 s | v_R 持续低于阈值的时长 |
| `failure_osc_count` | 3 | 窗口内 >90° 航向反转次数 |
| `failure_osc_angle_deg` | 90° | 反转判据 |
| 触发状态 | `FAILED` | 停车并停止导航；不是 Gazebo 进程退出 |

### 6.6 DBSCAN 遮挡

| 参数 | 值 |
|---|---:|
| `dbscan_enabled` | true |
| `dbscan_eps` | 0.35 m |
| `dbscan_min_samples` | 3 |
| `gap_threshold` | 0.40 m |

每条 path 在 `(lateral, radial)` 平面做 DBSCAN；按最大 radial 排序，簇间前向
间隙 >0.40 m 视为遮挡/断崖，截断该簇及其以远。

---

## 7. A3D-E 脱困层配置

A3D-E 不改变 A3D 的 SS-Map、SVD、TFSI/TFSH 和稳定性阈值；只在规划结果之后
改写虚拟目标/路径。

### 7.1 状态机

```
NAVIGATE --D1/D2/D3/D4--> ESCAPE --goal-free/progress--> NAVIGATE
                                  \--Tmax--> ABORT
NAVIGATE --dG<=0.5--> ARRIVED
```

### 7.2 D1–D4

| 判据 | 阈值 | 说明 |
|---|---:|---|
| D1 合力塌缩 | `v_R<0.05` 持续 **3 s** | 力平衡/凹形陷阱 |
| D2 位置停滞 | 10 s 窗口位移 <0.5 m | **仿真默认关闭**（`d2_enabled=false`）；慢速 GUI 会误触发 |
| D3 航向振荡 | 10 s 内相邻 Δθ>90° 次数 ≥3 | 对称双通道 |
| D4 前向 h 塌缩 | 目标半周平均 h<0.25 持续 1 s | 感知边界/凹形预警 |
| 启动宽限 | `detect_grace=3 s` | 稀疏首帧不触发 |

### 7.3 虚拟目标

- 候选集：`h_i ≥ h_min=0.20` 且 A3D 候选；
- 虚拟目标在所选扇区方向、距机器人 \(r_s=6\) m；
- 若无候选：停车等待下一帧（不立即 ABORT）；
- ESCAPE 每 `replan_interval=5 s` 可按当前 h/失败记忆重选；
- 失败记忆 \(c_i=1-\min(1,n_i/3)\)，`fail_max=3`。

### 7.4 SA 能量与参数

\[
E(i)=-\left(w_h h_i+w_{goal}\cos(\beta_i-\beta_G)+w_{fail}c_i+w_{stab}m_i\right)
\]

- \(h_i\) 一次方，避免与 TFSF 的 \(h_i^2\) 双重放大；
- \(m_i\)：沿径向 cell 的非对称稳定性裕度：
  上坡 \(m_{pitch}=1-pitch/10\)（pitch≥0），下坡
  \(m_{pitch}=1+pitch/5\)（pitch<0），
  \(m_{roll}=1-|roll|/5\)，再对所有 cell 取最小值；
- 候选空间是 A3D 已有的 N=24 个离散扇区，无连续采样。

| 参数 | 值 |
|---|---:|
| `escape_selector` | `sa` / `greedy` / `random` / `off` |
| `w_h` / `w_goal` | 1.0 / **2.0** |
| `w_fail` / `w_stability` | 0.5 / 0.5 |
| `sa_iterations` | 40 |
| `sa_gamma` | 0.90 |
| `sa_p0` | 0.80（自适应 T0） |
| `sa_seed` | 7 |
| `h_min` / `h_free` | 0.20 / 0.30 |
| `exit_time` | 2.0 s |
| `min_escape_time` | 3.0 s |
| `min_escape_progress` | 0.2 m |
| `max_escape_time` | **120 s** → ABORT |
| `fail_max` | 3 |

ESCAPE 期间 TFSI/坡度门控不放松；退出要求真实目标扇区 ±2 的 h>0.30 持续
2 s，且距离有进展，或距离创新低；超过 120 s 转 ABORT。

---

## 8. 启动参数总表

### A3D / A3D-E 共用

| 参数 | 默认 | 说明 |
|---|---:|---|
| `goal_x` / `goal_y` | 22 / 0 | 任务目标 |
| `v_max` | 0.28 | m/s |
| `spawn_z` | 0.65 | concave 任务用 **2.75** |
| `drive_mode` | angle | A3D 发 setpoint |
| `control_mode` | **direct** | `V` 直控；actions 为备选 |
| `startup_spin` | true | 360° 建图 |
| `startup_spin_deg` | 360 | |
| `startup_spin_chunk_deg` | 90 | |
| `lower_transport` | sim | serial 为实车 |
| `lower_rate` | 30 Hz | bridge 发命令 |
| `control_rate_hz` | 20 Hz | A3D 规划 |
| `a3d_voxel` | 0.20 m | 每帧一次 |
| `map_window_mode` | distance | distance/ticks/time |
| `map_window_dist` | 10 m | 距离窗口 |
| `map_window` | 40 s | 仅 time 模式 |
| `headless` | false（建议显式 true） | `true` = `gz sim -s`，无 GUI |

### A3D-E 专属

| 参数 | 默认 |
|---|---:|
| `escape_enabled` | true |
| `failure_watchdog` | **false**（A3D-E 关闭基线看门狗） |
| `escape_selector` | sa |
| `escape_csv` | '' |
| `d1_v_ratio` / `d1_time` | 0.05 / 3.0 |
| `d2_enabled` | **false** |
| `d2_window` / `d2_displacement` | 10 / 0.5 |
| `d3_count` / `d3_angle_deg` / `d3_window` | 3 / 90 / 10 |
| `d4_forward_h` / `d4_time` | 0.25 / 1.0 |
| `detect_grace` | 3.0 |
| `h_min` / `h_free` | 0.20 / 0.30 |
| `exit_time` / `min_escape_time` | 2.0 / 3.0 |
| `max_escape_time` | 120 |
| `replan_interval` | 5.0 |
| `fail_max` | 3 |
| `sa_iterations` / `sa_gamma` / `sa_p0` | 40 / 0.90 / 0.80 |
| `w_h` / `w_goal` / `w_fail` / `w_stability` | 1.0 / 2.0 / 0.5 / 0.5 |

---

## 9. 版本隔离与消融

| 版本 | 节点 | 参数 | launch |
|---|---|---|---|
| A3D | `a3d_node` | `a3d_params.yaml` | `a3d_demo.launch.py` |
| A3D-E | `a3d_e_node` | `a3d_params.yaml` + `a3d_e_params.yaml` | `a3d_e_demo.launch.py` |

> **参数加载注意**：`a3d_params.yaml` 顶层使用通配节点名 `/**`，因此
> `a3d_node` 与 `a3d_e_node` 会加载同一套 A3D 参数；在此修复前，A3D-E 因为
> 顶层写的是 `a3d_node:` 而一直退回代码默认值（10°/5°/5°、flatness 0.93）。

A3D 基线只保留一个默认 `evaluate_planning()` hook；A3D-E 通过子类覆盖。
消融选择 `escape_selector=off|greedy|random|sa`；正式 A3D 基线仍用独立
`a3d_demo.launch.py`。

**A3D 标准基线**：`7f0dfff` 的 A3D 参数/20 Hz/路径门控/直接 V。当前唯一运行时
差异是 headless 启动改为 `gz sim -s`（无 GUI，避免 EGL 错误），不改变算法参数。

---

## 10. 快速核对命令

```bash
# 参数
ros2 param dump /a3d_node > /tmp/a3d_params_dump.yaml
ros2 param dump /a3d_e_node > /tmp/a3d_e_params_dump.yaml

# 话题
ros2 topic hz /livox/lidar/points
ros2 topic hz /a3d/motion_setpoint
ros2 topic echo /a3d_e/status
ros2 topic echo /odom --once

# 只跑一个任务（顺序，不并行）
python3 docs/thesis/ablation/run_ablation.py --only concave_26 --force

# 3D 路径
python3 docs/thesis/ablation/make_path3d.py
```
