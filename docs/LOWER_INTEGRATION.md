# 下位机接口适配：角度动作模式与 Gazebo 仿真器

> 目标：在不改下位机固件的前提下，让 A3D 上位机按现有 STM32F407 / Hiwonder RRC
> 的 UART1 动作协议运行，并在 Gazebo 里复现这套“小步 F/L/R 指令”的行为。

---

## 0. 当前实车尺度

| 项 | 值 |
| --- | --- |
| 车体 | 190 mm × 280 mm |
| 履带 | 中心距 150 mm，带宽 40 mm，轮径 50 mm，**接地长 130 mm** |
| 雷达 | Mid-360，光学中心离地 195 mm，前倾 5° |
| 下位机限速 | 软件 ±3.0 rps；空载实测/建议 **左 2.0 / 右 1.9 rps ≈ 0.314/0.298 m/s** |
| A3D path | 宽 0.57 m（3× 车宽），N=24；A3D 场半径 6 m，局部 SLAM R=15 m |

---

## 1. 下位机接口（来自 `HOST_UART.md` / `MOTOR_DRIVE.md`）

| 项 | 值 |
| --- | --- |
| 链路 | UART1，板载 TTL Type-C，115200 8N1 |
| 协议 | ASCII 行，`\n` 或 `\r\n` |
| 动作 | `F`/`F,<mm>` 前进，`B`/`B,<mm>` 后退，`L,<deg>` 左转，`R,<deg>` 右转，`S` 停，`?` 状态 |
| 语义 | `L/R` 是相对**本次转向开始时**的下位机 yaw；`F/B,<mm>` 用编码器里程闭环；最大 10 m |
| 回复 | `READY`、`OK ...`、`DONE ...`、`ERR`、`WARN ...`、`STATUS ...` |
| 打断 | 新指令立即停止当前动作并执行新动作；旧动作不再补 `DONE` |
| 转向闭环 | 下位机 QMI8658 yaw，约 30 Hz，P + 阻尼，1° 容差，0.12–0.8 rad/s，15 s 超时 |
| 速度环 | TIM7 100 Hz，JGB37 1980 计数/圈，左右履带中心距 150 mm，轮径 50 mm |
| 速度上限 | 3.0 rps ≈ **0.471 m/s**；默认巡航 0.30 m/s |

USART3 的 1 Mbps `0xAA55` 包虽然本来是 ROS 链路，但当前固件没有调用
`packet_handle_init()`，MOTOR 帧不会生效，因此本次适配走已经实测的 UART1 ASCII。

---

## 2. 上位机新增的两个模式

`a3d_node` 新增参数 `drive_mode`：

| 模式 | 行为 |
| --- | --- |
| `angle`（默认） | A3D 发布 `/a3d/motion_setpoint`（`linear.x=v`、`angular.z=ω`）；`lower_bridge` 把它拆成小步 `F/L/R`；`lower_emulator` 在 Gazebo 里执行 |
| `velocity` | 保持原行为：A3D 直接发布 `/cmd_vel` 给 Gazebo 履带控制器 |

`angle` 模式的控制链：

```
A3D 10 Hz
  └─ /a3d/motion_setpoint (v, ω)
       └─ lower_bridge 30 Hz
            ├─ 累积 Δs = v·dt, Δψ = ω·dt
            ├─ 优先发小角度 L/R（1–6°）
            └─ 发小距离 F/B（15–50 mm），等待 DONE
                 └─ lower_emulator（Gazebo）或真实 UART1
```

### 为什么不是直接 `/cmd_vel`

真实下位机 UART1 没有连续 `v,ω` 接口，只有动作级 `F/L/R`。直接把 10 Hz 的
`/cmd_vel` 接到 `F/L/R` 会变成“前进/转 90°”的离散跳跃；本方案把它拆成
**小步动作序列**，在动作之间用 `DONE` 或高频重发来逼近连续运动。

### `wait_for_done`

- `true`（默认）：每发一个动作等 `DONE` 再发下一个，距离/角度都按闭环完成，最稳；
- `false`：按 30 Hz 连续发小动作，新动作打断旧动作；更接近“高频小指令”，但
  实际执行的 F 距离/转角可能小于指令值，适合在实车上做实验。

---

## 3. 仿真器 `lower_emulator` 的保真度

它只模拟“动作层”，不模拟电机电流/减速箱：

| 真实下位机 | 仿真器 |
| --- | --- |
| QMI8658 yaw，约 30 Hz | 从 `/livox/imu` 取 yaw，按 30 Hz 采样 |
| 1° 容差，0.12–0.8 rad/s | 相同参数 |
| 15 s 转向超时 | 相同 |
| F/B 编码器距离闭环 | 以 0.30 m/s 积分距离，到点 `DONE` |
| 新指令打断 | 立即停止并执行新动作，不补旧 `DONE` |
| `READY` 每 2 s 重复 | 相同 |
| 100 Hz 速度环、200 Hz PWM | 由 Gazebo `TrackController` 抽象，不建模 |

**它不是电机模型**：真实车的打滑、履带张力、电池压降、QMI 零偏都没有在
Gazebo 里逐一复现；这些要在实车上标定。

---

## 4. 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `drive_mode` | `angle` | `angle` / `velocity` |
| `lower_transport` | `sim` | `sim` / `serial` |
| `lower_port` | `/dev/ttyUSB0` | 真实 UART1 设备 |
| `lower_baud` | `115200` | 固定 |
| `lower_speed` | `0.30` | 仿真器 F/B 速度 |
| `lower_rate` | `30.0` | bridge 累积/发送节拍 |
| `turn_min_deg` | `2.0` | 小于此角度先累积；必须大于下位机 1° 容差 |
| `turn_max_deg` | `6.0` | 单次 L/R 最大角度 |
| `forward_min_mm` | `15.0` | 小于此距离先累积 |
| `forward_max_mm` | `50.0` | 单次 F/B 最大距离 |
| `wait_for_done` | `true` | 等 DONE 再发下一条（actions 模式） |
| `control_mode` | `direct` | `direct` = `V,<l>,<r>`（仿真优先）；`actions` = 平顺性备选 |
| `max_rps_left/right` | 2.0 / 1.9 | direct 模式限幅，对应实测空载建议上限 |
| `wheel_radius` / `track_gauge` | 0.025 / 0.15 | V 模式 rps ↔ m/s、差速换算 |

A3D 的 `v_max` 默认已改为 **0.30 m/s**，低于下位机 0.471 m/s 的上限；`v_min`
改为 0.18 m/s。仿真里 `tracks_separation=0.15 m`、`steering_efficiency=0.5`
只影响 Gazebo 的履带物理，不参与 `angle` 模式的动作生成。

---

## 5. 运行

### 仿真（默认角度模式）

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=6 goal_y:=0 v_max:=0.30 \
  drive_mode:=angle lower_transport:=sim
```

### 旧连续速度模式（对照）

```bash
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  drive_mode:=velocity v_max:=0.30
```

### 真实下位机（UART1）

```bash
# 1. 串口权限（一次）
sudo usermod -aG dialout $USER
# 2. 安装 pyserial（若未装）
sudo apt install python3-serial

# 3. 只启动 A3D + bridge（不要启动 Gazebo 时手动跑这两个节点）
ros2 run a3d_nav a3d_node --ros-args \
  -p drive_mode:=angle -p v_max:=0.30 -p log_csv:=$HOME/.ros/a3d_real.csv
ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=serial -p port:=/dev/ttyUSB0 -p baud:=115200 \
  -p use_sim_time:=false -p wait_for_done:=true
```

真实链路启动后，bridge 等 `READY`，然后按 A3D 的 setpoint 发 `F/L/R`；串口断开
或 0.5 s 没有新 setpoint 时自动发 `S`。

---

## 6. 已完成验证

- Gazebo `a3d_course.sdf`，目标 `(6, 0)`，`drive_mode=angle`，默认参数：
  **约 100 s 到达 0.5 m 容差（实测 0.46 m，含 8 s 启动自转）**；期间 bridge
  发出数百条 F/B、L/R（随 `turn_min_deg` 调参变化），无 action timeout、无节点崩溃；
- `drive_mode=velocity` 旧模式回归通过：目标 `(3,0)` 正常到达，且不启动
  `lower_bridge` / `lower_emulator`；
- 真实 UART1 尚未接车验证；Livox/GNSS 实车数据后续打包后再调。

### 当前速度偏慢的原因

动作级接口是“前进—停—转—前进”的串行执行；即使小步 0.03–0.05 m，单次动作
也要等 `DONE`，所以平均速度低于 A3D 的 0.30 m/s（本次约 0.08–0.1 m/s）。这是
协议层的物理限制，不是 A3D 算法问题；可通过以下方式改善：

- `wait_for_done:=false` + 更小步长（实验性，实际距离会受打断影响）；
- 增大 `forward_max_mm` / `turn_max_deg`（更少动作、更大步）；
- 后续给下位机增加连续 `v,ω` 模式（本次不改固件）。

---


---

## 7. 启动 360° 建图（startup spin）

最初部署时局部图只有前向扇区，直接开始导航会让 A3D 在后向/侧向缺少历史点。当前
实现了一个启动初始化：

```
lower_bridge 收到 READY
  → 依次发 L,90 × 4（共 360°，分块避免下位机 15 s 转向超时）
  → 每块等 DONE，再发下一块
A3D 同时：
  → state=SPINUP，暂停 _drive
  → 继续把每帧点云插入局部图（IMU yaw 变化，位置用 twist 积分保持≈0）
  → 收到 /a3d/startup_spin_done 后，reset theta_filt，进入 NAVIGATE
```

### 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `startup_spin` | `true` | A3D 是否等待启动旋转完成 |
| `startup_spin_deg` | `360` | bridge 执行的总角度；设 0 可关闭 |
| `startup_spin_chunk_deg` | `90` | 每块角度；4 块，避免单条 `L,360` 触发下位机 15 s 超时 |
| `startup_spin_timeout` | `60 s` | A3D 等待 bridge 完成的上限；bridge 单块内部 20 s 超时 |
| `use_odom_twist` | `true` | 用 IMU yaw + `/odom` 的 body twist 积分 x/y，不直接用 odom pose |
| `map_window` | `40 s` | 接地 130 mm 后自转约 30 s，窗口增大以保留完整 360° 图 |

### 为什么用 twist 积分

实测发现 Gazebo `TrackedVehicle` 的 `/odom` 在长时间原地旋转后 **yaw 会漂**：
360° 旋转结束后，odom 的 yaw 约 −140°，而 Gazebo ground truth 和 Livox IMU 的 yaw
约 −8.7°。A3D 原来直接用 `odom.pose.position`，旋转后会把“前进”积分成 x 负方向，
越走越远。

改为：

```
x += (cos(yaw_imu)*vx_body - sin(yaw_imu)*vy_body) * dt
y += (sin(yaw_imu)*vx_body + cos(yaw_imu)*vy_body) * dt
```

其中 `vx_body/vy_body` 来自 `/odom.twist`，`yaw` 来自 Livox IMU。这样启动旋转期间
x/y 基本保持 0，旋转结束后前进方向正确。

### 安全与边界

- 原地 360° 需要车体半径约 **0.20 m** 的净空（190×280 mm 车体半对角线约 0.17 m）；附近有墙/桌腿时，先把
  `startup_spin_deg:=0`、`startup_spin:=false` 关掉。
- 下位机 `L/R` 的 1° 容差和 0.8 rad/s 上限决定 360° 约 **8 s**（4×90°）。
  若实车只能 0.12 rad/s，总时间会超过 26 s；局部图 `map_window=20 s` 会丢掉
  最早的点。此时应提高下位机转向速度或临时增大 `map_window`。
- `READY NOYAW` 时下位机会回退编码器转向，仍可旋转，但角度精度下降。

### 实测

- Gazebo `a3d_course.sdf`，目标 `(6, 0)`；
- 路径门控前同一 6 m：actions 81.2 s / 0.80 m，direct 42.1 s / 0.44 m；
- 平顺性（Jerk、yaw rate）actions 更优；但用户指定仿真优先 direct，默认已改 direct；
- `V` 命令由 bridge 以 30 Hz 发送，带 0.2 s 心跳；60 s 无新指令下位机会自动停；
  bridge 的 setpoint 超时仍为 0.5 s，会先发 `S`；
- `drive_mode=velocity` 回归不启动旋转，仍正常到达。


### 行走策略对比

见 **[docs/thesis/smoothness/README.md](../thesis/smoothness/README.md)**：
actions 的 Jerk/yaw rate 更低，direct 的速度标准差略低、完成时间约为一半。
按用户指定，Gazebo 仿真默认 **direct**；`control_mode:=actions` 为平顺性备选。

## 8. 已知差异与风险

1. **两套 yaw**：A3D 用 Livox IMU，转向动作由下位机 QMI8658 闭环；两者零偏/尺度
   不一致时，`L,3°` 的实际转角和上位机期望有偏差。小步 + 频繁 A3D 纠偏可以压住，
   但长距离仍需标定 `IMU_YAW_SCALE` 或做 yaw 对齐。
2. **下位机轮距 150 mm vs 仿真 640 mm**：`angle` 模式不把仿真差速参数发给下位机，
   所以不受影响；但如果以后改回连续速度模式，必须按 150 mm 重算。
3. **绝对 yaw**：QMI8658 / ICM40609 都是 6 轴，无磁力计；长时间绝对航向会漂，
   需要 GNSS/RTK 双天线、磁力计或 SLAM。P0 的零偏补偿见
   [`docs/YAW_P0.md`](YAW_P0.md)（`yaw_source=fused`）。
4. **动作级延迟**：真实 UART1 10 ms 主循环 + 115200 波特率，`F/L/R` 的 `OK/DONE`
   往返约几十 ms；bridge 以 DONE 为节拍，控制周期会随动作长度变化。
5. **USART3 包协议未启用**：如果以后打开 `packet_handle_init()`，可走 1 Mbps 的
   连续电机速度包；届时需要重新设计“谁闭 yaw 环”，避免和 QMI 环冲突。
6. **`/odom` 源**：bridge 只发动作、不生成里程计。`src/a3de_deploy` 里的
   `a3de_odom` 先用「指令 setpoint + IMU 航向」做航位推算，让 A3D 能上车跑；
   它**没有打滑补偿**，10–20 m 内可用。长距离请换成下位机编码器或 LIO
   （`odom:=false` 关掉它即可），接口见 `src/a3de_deploy/README.md` §11。

---

## 9. 文件

| 文件 | 作用 |
| --- | --- |
| `src/a3d_nav/a3d_nav/lower_bridge.py` | A3D setpoint → `F/L/R/S` 动作序列 |
| `src/a3d_nav/a3d_nav/lower_emulator.py` | Gazebo 侧的下位机动作仿真器 |
| `src/a3d_nav/launch/a3d_demo.launch.py` | `drive_mode` / `lower_*` 参数与节点编排 |
| `src/a3d_nav/config/a3d_params.yaml` | `v_max=0.30`、`drive_mode=angle` |
| `docs/A3D复现备忘录.md` | A3D 算法与仿真的完整背景 |
