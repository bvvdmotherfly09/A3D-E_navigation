# 履带式地面机器人 Gazebo 仿真环境

> **ENU 全局层（2026-12-04，分支 `feat/enu-b2`）**：A3D/A3D-E 现在直接在
> **GNSS ENU** 下规划。`enu_bridge` 用 FAST-LIO 帧间增量做预测、低频门控
> GNSS 做位置观测，输出 `TF enu→map`、`/odom_enu` 与 `/enu/local_map`；
> FAST-LIO 的 `gnss_aid` 已关闭，GNSS 只被消费一次。参数、限制与验证见
> **[docs/ENU_B2.md](docs/ENU_B2.md)**。

ROS 2 **Lyrical** + Gazebo **Jetty**（gz-sim 10.5）下的履带差速地面机器人仿真，
包含 **Livox Mid-360 激光雷达 + 雷达内置 IMU + GNSS** 三类虚拟传感器，以及
160 m × 160 m 的起伏地形。

> **2026-12-01 位姿解耦**：A3D 控制帧（`fr2`，默认 16 Hz）与 FAST-LIO 位姿帧
> （`fr1`，≤10 Hz）解耦——帧间用履带指令递推、每个 LIO 帧硬覆盖，见
> [docs/A3DE_POSE_DECOUPLING.md](docs/A3DE_POSE_DECOUPLING.md)。
>
> **V2（2026-11-30）——定位与局部图换成 FAST-LIO2 紧耦合**。A3D/A3D-E 侧原有的
> 混合里程计（轮式 `/odom` twist + IMU yaw + 高度 ICP + GNSS 门控）与 2.5D
> `LocalMap` **已全部删除**；由 `src/fast_lio`（FAST-LIO2 ROS 2 移植，vendored）
> 提供 iEKF 位姿与 **15 m 半径局部点云图**：TF `map→lio_body→base_link`、
> `/lio/odometry`、`/lio/local_map`。A3D 只消费这两者，七模块本身未改。
> 新数据流、参数、验证与已知限制见
> **[docs/A3DE_FASTLIO_MIGRATION.md](docs/A3DE_FASTLIO_MIGRATION.md)**。
> 下方 V1.5/V1.2 的里程计/局部图描述为历史记录，运行命令中的
> `odom_topic:=` / `use_odom_twist:=` / `icp_mode:=` 已不再存在。
>
> **V1.5（2026-11-17）——本轮"可复现性 + 执行层"大版本**。修的是"让实验可信"的那一层，
> 算法主体（SS-Map / SVD 坡度 / TFSI-TFSH-TFSF / λ / 候选选优）未改：
>
> 1. **参数文件键名**：`a3d_e_params.yaml` 由 `a3d_e_node:` 改为 `/**`。此前 launch 的
>    `escape_selector`、`escape_csv`、`rear_point`、`h_min` 等**全部被静默忽略**
>    （46 个归档 run 里没有一个 escape CSV），A/B 实测同一棵树只改键名即可生效。
> 2. **自动出生高度**：`sim.launch.py` 的 `spawn_z` 默认 `auto`——读 world 的 heightmap，
>    在 `(spawn_x, spawn_y)` 采样后 `+0.09+0.20` 释放。valley 原来 0.65 m 会卡死在出生点
>    （0.01 m 位移），auto 给 0.823 m，**189 s 到达 0.44 m**。
> 3. **分级逃逸**：启动逃逸的门控在 ESCAPE 内部复用——虚拟点停滞（10 s 无 0.5 m 改善）
>    或合力塌缩且无进度 → L1→L2（换侧、取更远的点）；L2 再触发则**清空所有逃逸层级、
>    以当前位姿重启新逃逸**；重启上限 3 次后 ABORT。
> 4. **节点级 360° scan**：取代 `lower_bridge` 的 `L,90×4` 动作自转（握手不可靠）。
>    启动前一次、每次 ESCAPE 进入/重启各一次；扫描期间冻结规划并复位所有"无进展"时钟。
> 5. **绕圈兜底**：`d(VP)<3 m` 或 `|VP 方位|>60°` 时原地转（朝虚拟点），3 m 内取消
>    `v_min` 下限。
> 6. **转向增益标定与修复**：实测 Gazebo 实际偏航率是指令的 **2.00×**
>    （`steering_efficiency=0.5` 把 `B/η` 算进了指令换算），前进恰为 1.00×；
>    改为 **1.0** 后 `w_odom/w_cmd=1.00`。同时修掉 emulator 的两处零速写入
>    （每条 V 先写零、idle 时 50 Hz 写零）。
> 7. **实验编排**：`runs/` 提供固定口径的运行器、中途快照、时序/轨迹/热力图与报告生成。
>
> 注意：1–6 改变了执行层与逃逸行为，**V1.5 之前的所有到达率/耗时数字不可直接对比**。

> **V1.2.2（2026-11-16 凌晨）**：按“只改正前向 h/v 塌缩条件”修正——D4 的“前向”不再是
> ±34° 全局 envelope，而是 **0° 正前方这条 path 本身**：`candidates[0]` 不属于候选、或
> `h[0]<0.15`、且 `v_R<0.5`、且 2 m/300 帧无进度，才 ESCAPE。`goal_envelope` 回落 0.0，
> 避免把整个 ±34° 一起挡死。trap 验证：A3D-E 一次 ESCAPE（D3→链 46.6°）后 **0.42 m 到达**；
> A3D 基线仍 FAILED（属于该场景的正常结果）。虚拟点仍限定在侧面 lobes（160–200°）。
>
> **V1.2.1（2026-11-15 深夜）**：修复 ESCAPE 退出后的反复触发（D4 需前向塌缩 **且** 2 m/300 帧
> 进度门控，退出时复位判定点/θ/D1/D4 并给 100 帧宽限）；虚拟点避开 0°/180°（lobes 160–200°）；
> `goal_envelope` 真正生效（±0.6 rad，禁止 −60°/180° 自由路径）。注意：0.6 的 envelope 会让
> 正对陡丘的 A3D 在起步就无候选（v_R=0、FAILED），A3D-E 也停在原地；下一步需要按“前向是否真的
> 被挡”动态放宽 envelope，而不是全局 0.6。
>
> **V1.2（2026-11-15）**：真值里程计 `/odom_true`、实车稳定域 **仰 20°/俯 12°/滚转 ±10°**、
> SSLAM **距离窗口 10 m**、A3D-E **侧面 waypoint 链 + 相位终止 30° + 切向取点 + 侧向选择 +
> 目标扇区自由退出**。concave_26 中 A3D 在凹口 FAILED，A3D-E **2 个链点 / 56.8° / 57.5 m /
> 0.361 m ARRIVED**。完整算法与参数见
> **[docs/A3D_E_V1.2_算法与参数总览.md](docs/A3D_E_V1.2_算法与参数总览.md)**。

**实车部署**：`src/a3de_deploy` 提供完整的上车材料——`a3de_robot.launch.py`、
`config/robot.yaml`、指令级里程计 `a3de_odom`、上电自检 `a3de_preflight`、车上转向
标定 `a3de_bench_turn`、systemd/udev 资产；步骤见
**[src/a3de_deploy/README.md](src/a3de_deploy/README.md)**。

![terrain](docs/terrain_preview.png)

---

## 1. 环境内容

| 项目 | 实现 |
| --- | --- |
| 底盘 | 双履带差速（`gz-sim-tracked-vehicle-system` + `gz-sim-track-controller-system`），**190 × 280 mm，约 1.8 kg** |
| 激光雷达 | Livox Mid-360 近似：360° × (-7°~+52°)，0.1–40 m，10 Hz，640×32 射线（≈20.5 万点/秒） |
| IMU | 雷达内置 IMU，200 Hz，加速度计 / 陀螺仪带高斯噪声 |
| GNSS | 10 Hz，WGS84，ENU，水平噪声约 0.9 m、高程噪声 1.5 m |
| 地形 | 256×256 高度图，160 m × 160 m，起伏 0–4 m，含岩石与残墙 |
| 接口 | ROS 2 话题、TF、`/cmd_vel` 控制、`/clock` 仿真时钟 |
| 自检 | `sim_selftest.py` 自动检查时钟、点云、IMU、GNSS、TF 与行驶 |

仿真默认使用 **Gazebo 原生物理 + 传感器渲染**（Ogre2）。在 VMware 的软件渲染
（llvmpipe）下也能跑，帧率与实时因子见第 11 节。

---

## 2. 目录结构

```
ugv_tracked_sim/
├── README.md
├── build.sh                     # 跨 x86_64/arm64 的构建入口
├── colcon_defaults.yaml         # Release + ctest 默认参数
├── scripts/check_env.sh         # 环境自检（ROS/gz/Python/依赖）
├── docs/terrain_preview.png
├── docs/A3D复现备忘录.md       # A3D 复现的设计/参数/实验/局限（含 V1.1）
├── docs/a3d_course_result.png
├── docs/a3d_trap_result.png
├── docs/a3d_local_map_fusion.png
├── docs/a3d_dbscan_occlusion.png
├── docs/a3d_tfsf_heatmap.png
├── docs/a3d_svd_cells.png
├── docs/a3d_course_map_result.png
├── docs/a3d_params_snapshot.json
├── docs/ARM_DEPLOY.md           # Ubuntu arm64 迁移/部署说明
├── docs/LOWER_INTEGRATION.md    # STM32 下位机动作协议适配与仿真
├── docs/thesis/                 # 三地形长距离实验：CSV/参数/图像/说明
└── src/
    ├── ugv_description/          # 机器人模型（唯一数据源）
    │   ├── urdf/ugv.urdf.xacro   # 车体、履带、雷达/IMU/GNSS、Gazebo 插件
    │   └── rviz/ugv.rviz
    ├── ugv_gazebo/               # 世界、桥接、启动
    │   ├── worlds/terrain.sdf    # 起伏地形世界（默认）
    │   ├── worlds/flat.sdf       # 平地世界（调试用）
    │   ├── worlds/a3d_course.sdf # A3D 主场景（偏置陡丘绕行）
    │   ├── worlds/a3d_trap.sdf   # A3D 对照（正对陡丘的局部极小）
    │   ├── worlds/a3d_occlusion.sdf # 遮挡演示（矮墙阴影 + 浅台阶）
    │   ├── worlds/heightmap.png  # 256×256 高度图（0–4 m）
    │   ├── worlds/terrain_texture.png, flat_normal.png
    │   ├── config/ugv_bridge.yaml
    │   ├── launch/sim.launch.py
    │   └── scripts/
    │       ├── gen_heightmap.py  # 地形生成器
    │       ├── odom_tf.py        # odom → base_link TF
    │       └── sim_selftest.py   # 自动自检
    ├── livox_mid360_sim/         # 点云清洗（去 inf / 去近距自遮挡）
    │   └── src/livox_clean.cpp
    ├── a3de_deploy/               # 实车部署层（launch/参数/里程计/自检/systemd）
    └── a3d_nav/                  # A3D 吸引力势场寻路复现
        ├── a3d_nav/a3d_core.py   # 纯 NumPy 算法（SS-Map/TFSH/TFSF/转向因子/DBSCAN）
        ├── a3d_nav/local_map.py  # 2.5D 局部地图 + 高度 ICP（轻量局部 SLAM）
        ├── a3d_nav/a3d_node.py   # ROS 2 节点 + 控制 + RViz marker + 快照
        ├── a3d_nav/plot_debug.py # DBSCAN/TFSF/SVD/地图对比图
        ├── launch/a3d_demo.launch.py
        ├── config/a3d_params.yaml
        └── test/test_a3d_core.py
```

---

## 3. 依赖

当前机器已经装好：

- Ubuntu 26.04，ROS 2 **Lyrical**（`/opt/ros/lyrical`）
- Gazebo Jetty（`gz sim 10.5.0`，由 `ros_gz` 的 vendor 包提供）
- `ros_gz_sim`、`ros_gz_bridge`、`xacro`、`robot_state_publisher`、`rviz2`
- Python：`numpy`、`PIL`

若换机器，需要补：

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro \
                 ros-lyrical-robot-state-publisher ros-lyrical-rviz2
```

可选（做定位/导航时再装）：

```bash
sudo apt install ros-lyrical-robot-localization ros-lyrical-nav2-bringup
sudo apt install ros-lyrical-slam-toolbox ros-lyrical-teleop-twist-keyboard
```

检查 Gazebo 版本：

```bash
gz sim --version      # 应显示 10.5.x
```

---

## 4. 构建

```bash
cd <本目录>                       # ugv_tracked_sim/
./scripts/check_env.sh            # 检查 ROS / gz / Python 依赖
./build.sh                        # 默认 Release、最多 4 并行；arm64 同样可用
source install/setup.bash
```

也可以手工构建：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

> 如果 `colcon` 找不到 `ament_target_dependencies` 等旧接口，本工程已按 Lyrical
> 的现代 CMake 写法（`target_link_libraries` + imported targets）配置，无需处理。

---

## 5. 运行

```bash
# 带 Gazebo GUI（需要桌面环境 / DISPLAY）
ros2 launch ugv_gazebo sim.launch.py

# 无界面（服务器 + 离屏渲染），适合 SSH 或低配虚拟机
ros2 launch ugv_gazebo sim.launch.py headless:=true

# 平地世界 + RViz + 自定义出生点
ros2 launch ugv_gazebo sim.launch.py world:=flat.sdf rviz:=true spawn_z:=0.6
```

启动参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `world` | `terrain.sdf` | 世界文件名（在 `ugv_gazebo/worlds` 下）或绝对路径 |
| `headless` | `false` | 只启动 gz server（`gz sim -s`，不用 `--headless-rendering`） |
| `rviz` | `false` | 同时启动 RViz2（`ugv.rviz`） |
| `spawn_x/y/z/yaw` | `0/0/0.65/0` | 机器人初始位姿；`a3d_course` 地面约 0.5 m，0.65 m 对应 base_link 离地约 0.06 m 的释放高度 |
| `verbose` | `3` | Gazebo 日志等级 |

启动后 Gazebo 里应看到履带车落在起伏地形上；ROS 侧：

```bash
ros2 topic list
ros2 topic hz /livox/lidar/points     # ~10 Hz
ros2 topic hz /livox/imu              # ~200 Hz
ros2 topic hz /gnss/fix               # ~10 Hz
```

---

## 6. 自动自检

```bash
ros2 run ugv_gazebo sim_selftest.py
```

它会等待各话题、检查点云/IMU/GNSS 数值，再以 0.5 m/s 前进 5 s 校验里程计：

```
================ UGV simulation self-test ================
[PASS] clock  sim_time=17.014000000
[PASS] lidar  2375x1 = 2375 points, fields=['intensity', 'ring', 'x', 'y', 'z'], frame=livox_frame, all_finite=True
[PASS] imu    |a|=9.80 m/s^2 (a.z=9.80), gyro=(-0.000,0.002,0.000) rad/s, frame=imu_link
[PASS] gnss   status=0, lat=39.9042011, lon=116.4073991, alt=46.76 m, frame=gnss_link
[PASS] tf     odom->base_link = (0.00, 0.00, 0.00)
[PASS] drive  commanded 0.5 m/s for 5s, odometry moved 2.52 m
=========================================================
RESULT: PASS
```

> 点数会随所处位置/朝向变化；朝天射线无回波，清洗后每帧约 2–5 千点属正常。

---

## 7. 话题与坐标系

### 7.1 话题

| ROS 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | GZ → ROS | 仿真时间，节点需 `use_sim_time:=true` |
| `/livox/lidar/points` | `sensor_msgs/PointCloud2` | GZ → ROS | 清洗后的点云（无 inf），字段 `x y z intensity ring` |
| `/livox/lidar/points_raw` | `sensor_msgs/PointCloud2` | GZ → ROS | 原始点云，无回波射线为 `inf` |
| `/livox/imu` | `sensor_msgs/Imu` | GZ → ROS | 雷达内置 IMU |
| `/gnss/fix` | `sensor_msgs/NavSatFix` | GZ → ROS | GNSS，`status=0`（FIX） |
| `/odom` | `nav_msgs/Odometry` | GZ → ROS | 履带差速里程计（2D，会漂移） |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → GZ | 只使用 `linear.x`、`angular.z` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | ROS | `odom_tf.py` + `robot_state_publisher` |

### 7.2 TF 树

```
map ──(静态, 单位阵)──> odom ──(/odom)──> base_link
                                            ├── left_track
                                            ├── right_track
                                            ├── livox_frame   (雷达)
                                            ├── imu_link      (雷达内 IMU，与 livox_frame 几乎重合)
                                            └── gnss_link     (GNSS 天线)
```

- `map → odom` 仅用于让 RViz 有固定坐标系；有 GNSS/EKF 后应由定位节点接管（见第 12 节）。
- 车体坐标满足 REP-103：x 前、y 左、z 上。

### 7.3 清洗节点 `livox_clean`

Gazebo 的 GPU 雷达对“没打中任何东西”的射线发布 `+inf`，真实 Livox 驱动会丢弃。
`livox_clean` 订阅 `points_raw`，滤除 `inf/NaN` 与 `<0.3 m` 的点，再发布
`/livox/lidar/points`。把 `<samples>` 调大后它依然能实时处理。

---

## 8. 控制

```bash
# 前进 0.3 m/s（当前小底盘；旧大模型可用 0.6）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3}, angular: {z: 0.0}}'

# 原地左转 0.8 rad/s
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.8}}'

# 停车
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

键控（需安装 `teleop_twist_keyboard`）：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

差速原理（`TrackedVehicle`）：

```
v_right = v + ω · B / (2 · η)
v_left  = v − ω · B / (2 · η)
```

`B = tracks_separation = 0.15 m`，**`η = steering_efficiency = 1.0`**（2026-11-17 由 0.5 改回：
该系数把 `B/η` 算进指令换算，η=0.5 会让实际偏航率变成指令的 **2 倍**——标定实测
`w_true/w_cmd=1.96–1.98`、`w_odom/w_cmd=2.00`，而前进增益恰为 1.00；改成 1.0 后
`w_odom/w_cmd=1.00`、`w_true/w_cmd=0.97–1.02`）。履带打滑若要建模，请另加显式系数。
左右履带速度限幅 **±0.5 m/s**（对应实车 3 rps × π × 50 mm ≈ 0.47 m/s）。相关参数在
`src/ugv_description/urdf/ugv.urdf.xacro` 末尾的 `<plugin>` 中修改。

> 没有设置 `max_command_age`：单条 `--once` 命令会一直生效。需要“失联停车”时，
> 给两个 `TrackController` 加 `<max_command_age>0.5</max_command_age>` 即可。

---

## 9. 传感器参数

### 9.1 Livox Mid-360（`livox_frame`）

| 参数 | 值 |
| --- | --- |
| 水平视场 | 360°（640 条射线，步进 0.56°） |
| 垂直视场 | −7° ~ +52°（32 线，约 1.9°/线） |
| 测距 | 0.10–40 m，分辨率 1 cm |
| 频率 | 10 Hz（约 20.5 万射线/秒，接近真机 20 万点/秒） |
| 安装 | 车体上方，光学中心离地 **195 mm**，**前倾 5°**（`lidar_pitch=0.0873`） |

**与真机的差异**：Mid-360 是非重复扫描（花瓣形），这里用均匀栅格近似；同时
Gazebo 一次扫描是“瞬时”的，不做运动畸变。对低速履带车（≤1 m/s）影响很小；
做高速 LIO 研究时可把 `<update_rate>` 提高到 20–30 Hz 来减小误差。

195 mm 高度下，水平安装的最低光束 −7° 对应地面 **1.59 m**；5° 前倾后最低光束 −12°，
近场地面约 **0.92 m**，覆盖 A3D 的 `r_min=1.0 m`，同时上方 FOV 仍有 +47°。小倾角不会像
旧 0.70 m/20° 方案那样产生明显的后向盲区。

### 9.2 IMU（`imu_link`，雷达内置）

| 参数 | 值 |
| --- | --- |
| 频率 | 200 Hz |
| 陀螺噪声 | σ = 0.0015 rad/s |
| 加速度噪声 | σ = 0.03 m/s² |
| 静止读数 | `a.z ≈ +9.8 m/s²`（比力，与真实 IMU 一致） |

朝向为相对初始位姿的估计（真机 Mid-360 无磁力计，不提供绝对航向）。
`linear_acceleration` 与 `angular_velocity` 均在 `imu_link` 下，符合 REP-103。

### 9.3 GNSS（`gnss_link`）

| 参数 | 值 |
| --- | --- |
| 频率 | 10 Hz |
| 参考点 | 39.9042°N, 116.4074°E, 43.5 m（北京） |
| 水平噪声 | 8×10⁻⁶ °（≈0.9 m） |
| 高程噪声 | 1.5 m |

> **坑**：gz-sim 的水平位置噪声单位是**度**，不是米。写 `0.8` 会让经纬度
> 抖动 ±80 km。要改噪声请保持 10⁻⁵ 量级。

---

## 10. 地形与修改

`heightmap.png` 为 8 位灰度图，数值 0–255 线性映射到 `heightmap.sdf` 中
`<size>160 160 4.0</size>` 的 0–4 m。原点附近有半径 4 m 的平整区，便于出生。

重新生成（在 `src/ugv_gazebo/worlds` 下执行）：

```bash
cd src/ugv_gazebo/worlds
ros2 run ugv_gazebo gen_heightmap.py --size 160 --pixels 256 --height 4.0 \
    --seed 7 --flat-radius 4 --out heightmap.png --texture terrain_texture.png
```

- `--pixels` 必须是 2 的幂（Ogre2 渲染高度图的限制，256/512 均可）。
- 高度图坐标：`col = (x/160+0.5)·(N−1)`，`row = (0.5−y/160)·(N−1)`（y 轴翻转）。
- 改完重新 `colcon build --symlink-install`（或直接用源目录运行时无需重编）。

地形上的静态物体在 `terrain.sdf` 里：4 块岩石 + 1 段残墙，坐标与高度都按
高度图采样过，可直接增删。**换了随机种子后请重新采样物体高度**，否则石头可能
悬空或埋没。

---

## 11. 性能与 VMware 注意事项

当前虚拟机：8 核、3.3 GB 内存、VMware SVGA（无 GPU 直通），Gazebo 用 llvmpipe
软件渲染。实测（headless）：雷达 10.1 Hz、IMU 200.2 Hz、GNSS 10.0 Hz、里程计
50.0 Hz，行驶 5 s 前进 2.52 m，基本实时。

调优建议：

1. **关 GUI 跑算法**：`headless:=true`，可省大量 CPU。
2. **降雷达密度**：把 `ugv.urdf.xacro` 里 `<samples>640</samples>` 改成 480、
   `<vertical>` 的 32 改成 24；或把 `update_rate` 降到 5–10 Hz。
3. **物理步长**：`terrain.sdf` 的 `max_step_size` 从 0.002 调到 0.004（地形平缓时
   足够），可明显提高实时因子。
4. **内存**：3 GB 偏紧；GUI + RViz + SLAM 同时开容易 OOM，建议加到 6–8 GB。
5. **VMware 3D 加速**：虚拟机设置里勾选 “Accelerate 3D graphics”，并安装
   `open-vm-tools-desktop`；否则 `gz sim` GUI 可能黑屏或极慢。
6. 仅在确实没有显示时用 `headless:=true`；有桌面时 GUI 更直观。

查看实时因子：

```bash
gz topic -e -t /world/terrain/stats -n 1
```

---

## 12. 与定位 / SLAM 集成

TF 已经就绪，所有节点记得加 `use_sim_time:=true`。

### 12.1 GNSS + IMU + 轮式里程计融合（robot_localization）

安装后可用 EKF 输出 `map→odom`，替换 `odom_tf.py` 的静态 `map→odom`：

```bash
sudo apt install ros-lyrical-robot-localization
```

EKF 输入：`/odom`（`vx`, `vyaw`）、`/livox/imu`（角速度/加速度）、`/gnss/fix`
（经纬度）。注意把 `odom_tf.py` 的 `publish_map_to_odom` 设为 `false`，避免与
EKF 抢同一段 TF。

### 12.2 激光惯性里程计

- 点云是标准 `PointCloud2`（`x y z intensity ring`），无逐点时间偏移，
  适合 PointCloud2 接口的 LIO / 建图节点。
- FAST-LIO2 等使用 `livox_ros_driver2/msg/CustomMsg` 的节点需要一个
  PointCloud2 → CustomMsg 的转换（`offset_time` 全 0 即可，因为本仿真扫描是
  瞬时的）；本工程未内置该消息包，避免与真实驱动同名冲突。
- 需要更密点云时，把 `<samples>` 提到 1024、`<vertical>` 提到 48。

### 12.3 典型检查

```bash
ros2 run tf2_tools view_frames          # 生成 frames.pdf
ros2 topic echo --once /gnss/fix
ros2 topic echo --once /livox/imu
ros2 run tf2_ros tf2_echo odom base_link
```

---

## 13. 常见问题

| 现象 | 处理 |
| --- | --- |
| `gz sim` 报 `Unable to find world` / 地形贴图丢失 | 通过 `ros2 launch` 启动（会设置 `GZ_SIM_RESOURCE_PATH`），不要直接 `gz sim terrain.sdf` |
| GUI 黑屏 / 打不开 | 检查 `echo $DISPLAY`；VMware 开启 3D 加速；或先用 `headless:=true` |
| `Failed opening file ~/.gz/sim/log/...` | 家目录只读或无权限；`mkdir -p ~/.gz/sim/log`，或用 `HOME=/tmp/gzhome` 启动 |
| 机器人出生就掉下去 | `spawn_z` 太小或高度图被改；地形原点约 1.92 m，用 `spawn_z:=3` 试 |
| 点云为空 / 全是 inf | 确认订阅的是 `/livox/lidar/points`（清洗后）；`points_raw` 含 inf 属正常 |
| `Entity creation successful` 但仍看不到车 | 模型重名；先关掉旧的 gz 进程，或改 `-name` |
| 仿真很慢、RTF < 0.5 | 见第 11 节；优先 `headless:=true`、降雷达线数、加内存 |
| 车原地打滑/转向不足 | 调大履带碰撞体 `<mu>`；`steering_efficiency` 保持 1.0（改小会放大偏航率，见 §8 标定） |

---

## 14. 已验证结果（旧 0.82 m 大模型）

> 以下是 2026-10 大模型的结果，保留作历史对照；当前 0.19 m 实车尺度见 §18。

在本机（Ubuntu 26.04 + ROS 2 Lyrical + gz-sim 10.5，headless）实测：

- 机器人从 2.6 m 高度落到地形（地面 ≈1.92 m）并稳定，无穿透；
- 前进 0.5 m/s × 5 s，里程计位移 2.52 m；
- 以 0.7 m/s + 0.12 rad/s 绕行 28 s，高程在 1.86–2.42 m 之间变化，
  俯仰/横滚随地形变化（最大约 11°/5°），未翻车、未卡住；
- 雷达 10.1 Hz / 20 480 射线每帧，清洗后全为有限值；
- IMU 200.2 Hz，静止 |a|≈9.8 m/s²；
- GNSS 经度/纬度误差约 1 m，`status=0`；
- `sim_selftest.py` 全部 PASS。

A3D 复现（`a3d_nav`，详见第 15 节与备忘录）：

- 主场景 `a3d_course.sdf`：绕开偏置陡丘，**26.1 m / 118 s 到达，终点误差 1.48 m**；
- 陷阱场景 `a3d_trap.sdf`：正对陡丘时前进 2.4 m 后 **v_R→0.034 原地停住**（A3D 固有局部极小，A3D-E 的基线）；
- 单帧处理 **28.9 ms 中位数（20 Hz，P95 40.4 ms）**（N=24、voxel 0.20 m、DBSCAN + SVD）。
- **V1.1 多帧局部地图**：有效 cell 从 ~40/140 提升到 70–100/140，遮挡场景 DBSCAN 截断 1.8 m 阴影；见 §15 与备忘录 §11。


---

## 15. A3D 吸引力势场寻路复现（`a3d_nav`）

在履带车 + Mid-360 上复现了 A3D 的地形自由空间吸引力与转向因子：SS-Map（**N=24** 条矩形扇区走廊，path 宽 **0.57 m = 3×车宽**）→ 每 cell 的 SVD 坡度 → TFSI/TFSH → TFSF（`h_i²·u_i`）→ 转向因子 λ → 合力 `F_R`、`θ_R`、`v_R`，再经运动学适配层输出 `/cmd_vel`。

```bash
# 主场景：偏置陡丘绕行（默认）
ros2 launch a3d_nav a3d_demo.launch.py

# 无界面 + 记录 CSV
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0 spawn_z:=0.65 \
  log_csv:=$HOME/.ros/a3d_course.csv

# 陷阱对照（正对陡丘）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0

# 结果绘图
ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_course.csv \
  --heightmap src/ugv_gazebo/worlds/heightmap_a3d.png --goal 22 0 --out a3d.png
```

输入 `/livox/lidar/points` + `/livox/imu` + `/odom`，输出 `/cmd_vel`、`/a3d/markers`、`/a3d/status`；RViz 中蓝色/绿色线段为按 `h_i` 着色的扇区，青色箭头为合力，红色箭头为行驶方向。

### 15.1 多帧局部地图与过程可视化（V1.1）

`a3d_nav` 现在带一个机器人中心的 2.5D 局部地图（`0.15 m` 网格、`R=15 m`、`40 s` 时间窗）：IMU 水平化 + 轮式里程计预测 + 高度 ICP，只保留 R 内格子；A3D、DBSCAN、SVD 都在融合点云上运行。这样填补了单帧 Livox 的环间空隙与后向盲区，也避免了“移动后点云偏移”。

```bash
# 融合地图版主场景（默认即开启）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0

# 单帧回退对比
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  use_map_for_a3d:=false dbscan_enabled:=false

# 录制过程快照（每 60 帧一个 pkl，附 params.json）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_occlusion.sdf spawn_z:=0.6 goal_x:=22 goal_y:=0 \
  debug_dir:=$HOME/.ros/a3d_debug dump_every:=60

# 出图：DBSCAN 前后 / TFSF 辐射热力图 / cell SVD / 单帧-地图对比
ros2 run a3d_nav plot_a3d_debug --snapshot ~/.ros/a3d_debug/snapshot_01.pkl \
  --out-prefix docs/a3d --which all
```

相关参数：`map_enabled`、`use_map_for_a3d`、`map_res`、`map_radius`、`map_window`、`icp_mode`（`none`/`z`/`4dof`）、`dbscan_enabled`、`dbscan_eps`、`dbscan_min_samples`、`gap_threshold`、`debug_dir`。

图：![局部地图与单帧对比](docs/a3d_local_map_fusion.png)、![DBSCAN](docs/a3d_dbscan_occlusion.png)、![TFSF 热力图](docs/a3d_tfsf_heatmap.png)、![SVD](docs/a3d_svd_cells.png)。

设计取舍、公式对照、参数、实验结果与局限见 **[docs/A3D复现备忘录.md](docs/A3D复现备忘录.md)**（§11 为本次增补），参数快照见 **[docs/a3d_params_snapshot.json](docs/a3d_params_snapshot.json)**。


---

## 16. 迁移到 Ubuntu ARM 开发板

四个包已统一为 `ament_cmake`（`a3d_nav` 使用 `ament_cmake_python`），没有 x86 专用指令/路径，可在 Ubuntu arm64 板（RK3588、Jetson、树莓派等）上原生编译：

```bash
./scripts/check_env.sh
./build.sh                 # 4 GB 板可用 JOBS=2 ./build.sh
source install/setup.bash
ros2 launch ugv_gazebo sim.launch.py headless:=true
```

CMake 的可移植处理：默认 Release、`cxx_std_17`、无 `-march=native`、`sensor_msgs` 链接三层回退、Python 包用 `ament_python_install_package()` 安装、脚本入口用薄封装。完整环境矩阵、依赖安装、性能调优与常见问题见 **[docs/ARM_DEPLOY.md](docs/ARM_DEPLOY.md)**。


---

## 17. 下位机接口（默认 direct V，兼容 F/L/R）

A3D 发布 `/a3d/motion_setpoint`，`lower_bridge` 默认转成 `V,<l>,<r>` 直控，
30 Hz 下发；`control_mode:=actions` 可退回小步 `F/L/R`。真实 UART1 两种都支持，
当前仿真按用户要求**优先 direct V**。

```bash
# 仿真（默认 direct V）
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.28

# 平顺性备选：小步动作
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.28 control_mode:=actions

# 真实 UART1
ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=serial -p port:=/dev/ttyUSB0 -p use_sim_time:=false
```

关键参数：`drive_mode`、`lower_transport`、`lower_port`、`lower_rate`、
`control_mode`、`turn_min_deg/turn_max_deg`、`forward_min_mm/forward_max_mm`。
默认启动时 `lower_bridge` 会先让车原地转 **360°**（`L,90`×4），A3D 同时建图，
转完后进入导航；紧空间可设 `startup_spin_deg:=0`、`startup_spin:=false` 关闭。
真实 UART1 为 115200 ASCII；`V` 为左右履带 rps，`F/B/L/R/S` 仍兼容；细节见
**[docs/LOWER_INTEGRATION.md](docs/LOWER_INTEGRATION.md)**。


---

## 18. 当前实车尺度与 A3D 参数（2026-11）

| 项 | 值 |
| --- | --- |
| 车体 | **190 mm（宽）× 280 mm（长）× 100 mm（高，假设）** |
| 履带 | 中心距 **150 mm**，带宽 40 mm，轮径 50 mm，**接地长 130 mm**；限幅左 2.0 rps / 右 1.9 rps（0.314/0.298 m/s） |
| 质量 | 车体 1.2 kg + 两条履带 0.25×2 + 传感器 0.14 ≈ **1.84 kg**（质量/惯量为估算，实测后可改 URDF） |
| 雷达 | Livox Mid-360，光学中心离地 **195 mm**，前倾 **5°** |
| path 宽 | **0.57 m = 3× 车宽**（A3D `robot_width`） |
| path 数 | **N=24**（用户要求降算力）；15°/条 |
| A3D 半径 | `r_min=1.0 m`，`r_max=6.0 m`（局部 SLAM 仍 R=15 m），`cell_size=1.0 m`，M=5 |
| 控制 | `v_max=0.28`，`v_min=0.18`，`lookahead=1.0`，`max_yaw_rate=0.8`，`goal_tolerance=0.5`；**默认 `control_mode=direct`（V 直控）** |
| 地图 | `map_res=0.15 m`，`map_radius=15 m`（不变），`map_window=40 s`，`min_point_range=0.5 m` |
| 转向分布 | **sigmoid**，`lambda_min=0.20`、`lambda_max=2.00`、`sigmoid_k=1.2` |
| 行走策略 | **默认 direct**（`V` 直控，30 Hz）；`control_mode:=actions` 为平顺性备选 |
| 启动 | 360° 自转建图（`L,90`×4），约 30 s（接地 130 mm） |

**仿真验证**：`a3d_course.sdf`，目标 `(6,0)`，V 直控；门控 + 目标对齐后 6 m 测试约
54.2 s、终点 **0.46 m**；20 Hz 下 A3D 单帧中位数 **28.9 ms**（N=24，x86）。


---

### 18.1 路径硬门控（2026-11-08）

- 每条 path 从 6 m 势场圆计算；局部 SSLAM 仍 15 m / 100 ms 更新；
- 6 m 点云每个 SSLAM 帧只提取一次；DBSCAN 对 path 做遮挡/断崖截断（`dbscan_enabled=true`）；
- N=24、path 宽 0.57 m；第 0 条 path 严格沿当前车头 +x（0°），其余每 15°；
- 每个 cell 的 SVD pitch/roll 在 **重力水平化后的点云**上计算，是重力学绝对坡度；
- `flatness = cos(pitch)·cos(roll)`；路径平整度取**截断后**可用 cell 的平均值；
- 任一 cell 超限时，从该 cell 起到更远 cell 全部不计入 h/flatness/吸引力；
  近端仍可走，截断后不足 2 个 cell 才不候选；
- 候选条件：至少 2 个有效 cell、`flatness ≥ 0.92`（roll=0 时约 23°）；最近 cell 的
  硬性要求默认关闭（DBSCAN 会去掉近场稀疏点，严格近场门控反而使平地停车）；
  不满足的 path 直接不参与吸引力比较；
- 在候选中选 `λ_i·h_i²·cos²(Δψ_goal)` 最大的 path（含目标方向对齐项）；若没有候选，`v_ratio=0`（停车），
  不允许“强行爬陡坡”；
- 该门控是第四场景“爬上陡山”的修正；阈值可在 `a3d_params.yaml` 调整。

### 18.2 行走策略对比（6 m，N=24/r_max=6）

| 指标 | actions | direct |
| --- | ---: | ---: |
| 完成时间 | 81.2 s | **42.1 s** |
| 终点误差 | 0.80 m | **0.44 m** |
| 速度标准差 | 0.079 | **0.068** |
| 加速度 RMS | **0.052** | 0.077 |
| Jerk RMS | **0.39** | 0.82 |
| 偏航角速度 RMS | **2.8 °/s** | 8.6 °/s |

平顺性上 actions 更优，但按用户指定，Gazebo 仿真**优先 direct V**；actions 作为备选。
详见
[docs/thesis/smoothness/README.md](docs/thesis/smoothness/README.md)。

---

### 18.3 20 Hz 控制频率（第四场景 slalom）

- 雷达回调只更新 15 m SSLAM 和 6 m 点云缓存；`control_rate_hz=20` 定时器用缓存
  重新规划，避免 10 Hz 回调里重复做地图提取；
- 每帧一次 `a3d_voxel=0.20 m` 降采样，20 Hz 定时器复用；
- 实测：控制频率中位数 **20.00 Hz**，A3D 单帧中位数 **28.9 ms**（P95 40.4 ms）；
- slalom 28 m：**0.442 m 到达**，220.1 s，路径 28.22 m；
- 详见 **[docs/thesis/freq20/README.md](docs/thesis/freq20/README.md)**。

![20 Hz control](docs/thesis/freq20/control_performance.png)

## 19. 多地形长距离实验（论文留档）

最新四场景（N=24、r_max=6、sigmoid λ、V 直控、含中途极坐标/SLAM/CELL/3D 路径）
见 **[docs/thesis/latest/README.md](docs/thesis/latest/README.md)**。




四个场景（主场景 22 m + rolling 26 m + valley 32 m + slalom 28 m）在最新配置下重跑，
中途极坐标、局部 SLAM、CELL 吸引力、路径 3D 都在
**[docs/thesis/latest/README.md](docs/thesis/latest/README.md)**。

| 场景 | 路径 | 时间 | 终点误差 | 到达(≤0.5 m) |
| --- | ---: | ---: | ---: | :---: |
| Main course | 22.69 m | 219.3 s | **0.362 m** | ✅ |
| Rolling hills | 25.59 m | 196.1 s | **0.434 m** | ✅ |
| Valley corridor | 31.64 m | 230.8 s | 0.601 m | ❌（终点振荡） |
| Slalom hills | 32.35 m | 209.4 s | **0.470 m** | ✅ |

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_valley.sdf goal_x:=32 goal_y:=0 v_max:=0.28 spawn_z:=0.65 \
  drive_mode:=angle control_mode:=direct startup_spin:=false startup_spin_deg:=0.0 \
  log_csv:=$PWD/docs/thesis/latest/valley/valley.csv
```

![最新四场景](docs/thesis/latest/figures/comparison_latest.png)

> `docs/thesis/latest/` 的四场景数据采集于**路径硬门控之前**（N24/r6/sigmoid/V 直控但
> 未启用 flatness 门控）；当前代码已加入门控，需重跑才能得到门控后的定量结果。
> 2026-11-06 的旧配置数据保留在 [docs/thesis/README.md](docs/thesis/README.md)。

---

## 20. A3D-E 脱困扩展（V1.0 原型）

A3D-E 以 **A3D 的唯一 planning hook** 接入，A3D 基线代码/参数/launch 保持独立：

- 新增 `a3d_e_core.py`（D1–D4、虚拟扇区、SA、退出/ABORT）；
- 新增 `a3d_e_node.py`（继承 A3DNode，覆盖 `evaluate_planning`）；
- 新增 `a3d_e_params.yaml` / `a3d_e_demo.launch.py`；
- A3D 基线只增加一个默认空实现的 hook，行为不变。

```bash
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=a3d_trap.sdf goal_x:=22 goal_y:=0 spawn_z:=2.4 \
  escape_selector:=sa
```

消融：`escape_selector:=off|greedy|random|sa`；A3D 基线仍用 `a3d_demo.launch.py`。

**2026-11-15 concave 验证**：侧向选择 + 切向取点 + 目标扇区自由的
`phase_stop_deg=30°` 链，2 个点/56.8° 从右侧绕过脊线，**0.361 m 到达
（ARRIVED）**，路径 57.5 m；同参数 A3D 在凹口 FAILED。详见
**[side](docs/thesis/ablation/data/concave_26_side/README.md)**；
30° 非切向对照 `concave_26_chain30/`，2°/10°/goalexit 见
`concave_26_chain/`、`concave_26_chain10/`、`concave_26_goalexit/`。
详见 **[docs/A3D_E.md](docs/A3D_E.md)**。

---

## 20.1 完整仿真配置总表

底盘、传感器、接口、SLAM、A3D/A3D-E 参数、SVD pitch/roll 与空间吸引力公式、
稳定性阈值统一整理在 **[docs/SIM_CONFIG.md](docs/SIM_CONFIG.md)**。

## 21. concave 单组 A3D/A3D-E 对照

concave_26 一组（新阈值 + 截断策略）：

| 指标 | A3D | A3D-E |
| --- | ---: | ---: |
| 路径 | 25.88 m | 25.93 m |
| 时间 | 291.0 s | 286.6 s |
| 终点误差 | 0.53 m | 0.69 m |
| 导航状态 | **FAILED @132.05 s** | **NAVIGATE → ABORT** |
| ESCAPE/ABORT | — | 2206 / 523 tick |

A3D 看门狗在 128.1 s 判定 `stuck: 0.48m in 10s` 并停车；A3D-E 关闭基线看门狗，
通过 ESCAPE 未硬失败，但终点仍 0.69 m（未进 0.5 m 容差）。3D 路径、中途极坐标/
CELL/SLAM、watchdog 诊断见 **[docs/thesis/ablation/README.md](docs/thesis/ablation/README.md)**。
