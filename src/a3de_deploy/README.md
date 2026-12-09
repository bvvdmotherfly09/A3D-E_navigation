# A3D-E V3 实车部署包（`a3de_deploy`）

V3 = **V1.5 2.5D LocalMap + P0 yaw + 低频 GNSS ENU**，**不引入 FAST-LIO**。
本包把 A3D-E 从 Gazebo 搬到履带实车：机器人 launch、V3 参数、命令/陀螺
里程计、上电自检、转向标定、systemd/udev 资产。

> 旧 V2（FAST-LIO2 + M2 + enu_bridge）仍保留在 tag
> `v2.1-deploy-ready` / git 历史里；本包的 `a3de_robot.launch.py` 已替换为
> V3，不再启动 `fast_lio`、`surface_builder` 或 `enu_bridge`。

## 1. 节点与数据流

```text
/livox/lidar (PointCloud2) ─┐
/livox/imu ─────────────────┤
                            ├─ a3d_e_node（source=localmap_v15）
/a3d/motion_setpoint ──► a3de_odom ──► /odom + TF odom->base_link
                            │
/gnss/fix ──► SourceV15 内 1 s 中值 → 1 Hz ENU EKF → TF enu->odom
                            │
                            └─ A3D-E 在 ENU 规划 / 输出 /a3d/odometry
/a3d/motion_setpoint ──► lower_bridge ──► UART1 /dev/a3de_lower
```

- `a3de_odom`：把 **指令 setpoint** 与 IMU 陀螺积分成 `/odom`；没有编码器，
  是死推算，10–20 m 内可用。它也发布 `odom -> base_link`。
- `a3d_e_node`：`source=localmap_v15`，`localmap_frame=enu`，`yaw_source=fused`；
  局部图仍在 odom，输出位姿/点云转到 ENU。
- `lower_bridge`：A3D setpoint → STM32 `V,<l>,<r>` / 动作协议。
- Livox 驱动不由本包启动：先 `xfer_format:=1` 输出 PointCloud2。

## 2. 硬件与接线

| 部件 | 型号 / 规格 | 接口 | 备注 |
| --- | --- | --- | --- |
| 计算单元 | RK3588 / Jetson 等 arm64 | — | Ubuntu 24.04 + ROS 2 Jazzy 最省事 |
| 下位机 | STM32F407 + Hiwonder RRC | UART1，115200 8N1 | 板载 TTL Type-C |
| 激光雷达 | Livox Mid-360 | 以太网 UDP | 驱动给 `/livox/lidar`（PointCloud2）与 `/livox/imu` |
| GNSS | 单点/RTK 接收机 | 串口/网口 | V3 需要 `/gnss/fix` |
| 供电 | 12 V → 5 V/12 V | — | 雷达单独 12 V，共地 |
| 急停 | 硬件急停/遥控 | — | **必须能在软件之外切断履带** |

安装几何（与仿真一致）：

| 项 | 值 |
| --- | --- |
| 车体 | 190 × 280 × 100 mm，约 1.84 kg |
| 履带 | 中心距 150 mm，带宽 40 mm，轮径 50 mm |
| 雷达 | 光学中心离地 195 mm，前倾 5° |
| 限速 | 左 2.0 / 右 1.9 rps ≈ 0.314 / 0.298 m/s；`v_max=0.26` |

## 3. 编译

车上工作区只需 `a3d_nav` + `a3de_deploy`（以及 Livox 驱动）：

```bash
cd ~/a3de_ws
colcon build --packages-up-to a3d_nav a3de_deploy \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select a3de_deploy && colcon test-result --verbose
```

## 4. 上车流程

```bash
# 1) 驱动（另开）：Livox Mid-360，PointCloud2
ros2 launch livox_ros_driver2 msg_MID360_launch.py   # xfer_format:=1

# 2) 自检（不驱动车轮）
ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true goal_x:=8
# 另开：
ros2 run a3de_deploy a3de_preflight --port /dev/a3de_lower

# 3) 转向/前进标定（车轮会转，留 1.5 m）
ros2 run a3de_deploy a3de_bench_turn --pose-topic /odom

# 4) 跑任务（ENU 目标）
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8.0 goal_y:=0.0
```

`a3de_preflight` 的 V3 检查项：

| 项 | 判据 |
| --- | --- |
| `imu` | ≥150 Hz，`|a|≈9.8` |
| `cloud` | ≥7 Hz，有限点，有 frame |
| `odom` | ≥10 Hz，位姿有限，协方差非零 |
| `tf` | `enu->base_link` 与 `odom->base_link` 都可查 |
| `planner` | `/a3d/status` 有，source anchor ≥2 Hz，`map_points≥200` |
| `gnss` | ≥5 Hz，status≥0 |
| `lower` | `?` 2 s 内回 `STATUS`/`READY` |

## 5. 关键标定

### 5.1 航向

- 车头对准已知 ENU 方向时，`initial_psi` 设 0（或实际 odom→ENU 夹角）。
- `a3de_bench_turn --pose-topic /odom` 测 `w_measured/w_cmd`，填
  `odom_w_scale`；若 IMU 有有效 quaternion，可 `odom_use_orientation:=true`。
- `yaw_imu_offset` 是 IMU→base 安装角；`yaw_imu_scale` 是陀螺尺度。
- P0 的 `yaw_source=fused` 做 ZARU + 零偏补偿；上电静止 2–5 s 再走。

### 5.2 前进尺度

直线 10–20 m，比较指令/实际距离，填 `odom_v_scale`；再填
`predict_v_scale`（A3D 帧间递推）。

### 5.3 GNSS

- `gnss_ref_mode=first`：前 10 帧中值定 ENU 原点；`fixed` 用已知经纬度。
- `gnss_update_hz=1.0`，`gnss_window=10`（~1 s 中值），`gnss_gate_chi2=13.8`。
- 1 m 单点 GNSS 不要设 `gnss_min_sigma` 低于 0.5。

## 6. 参数

`config/robot.yaml` 用 `/**` 通配键（launch override 必须能覆盖）。核心：

| 参数 | 默认 | 含义 |
| --- | ---: | --- |
| `source` | `localmap_v15` | V3 |
| `localmap_frame` | `enu` | 输出 ENU |
| `yaw_source` | `fused` | P0 |
| `map_frame` | `enu` | A3D 规划系 |
| `odom_topic` | `/odom` | `a3de_odom` |
| `gnss_update_hz` | `1.0` | 低频修正 |
| `gnss_min_sigma` | `0.6` | 1 m GNSS 的量测下限 |
| `goal_tolerance` | `0.5` | 末端到达 |
| `v_max` | `0.26` | 履带限速 |

## 7. 局限（必须知道）

- **没有轮速编码器**：`a3de_odom` 是指令+陀螺死推算，打滑/侧滑不可观；
  10–20 m 内可用，长距离必须换编码器或 LIO。
- **没有绝对航向**：P0 只修零偏；长距离 yaw 仍会漂，需要双天线 RTK/磁力计。
- **1 m GNSS**：全局位置误差 ~1 m，窄门/凹腔末端可能差 1 m 以上。
- **V3 不保证消除 A3D-E 的逃逸随机性**；仿真中 concave 仍有失败 seed。
- 仿真证据见 [docs/V3_GNSS_LOCALIZATION.md](../../docs/V3_GNSS_LOCALIZATION.md)。

## 8. systemd / udev

```bash
sudo install -m 644 udev/99-a3de-lower.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/a3de_lower
```

systemd 单元在 `systemd/`；`scripts/install_on_robot.sh` 可打印/安装。
