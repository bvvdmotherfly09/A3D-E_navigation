# A3D-E 实车部署包（`a3de_deploy`）

把 `a3d_nav` 的 A3D / A3D-E 从 Gazebo 搬到履带实车上运行所需的一切：机器人
launch、实车参数、**FAST-LIO2 紧耦合里程计与 15 m 局部图**、上电自检、车上转向
标定、systemd/udev 资产。

> **ENU（2026-12-04）**：实车/A3D 现在直接在 **GNSS ENU** 下规划。
> `enu_bridge`（`a3d_nav`）用 FAST-LIO 帧间增量 + 低频门控 GNSS 估计 ENU 位姿，
> 发布 `TF enu→map`、`/odom_enu`、`/enu/local_map`；FAST-LIO 的 `gnss_aid`
> 已关闭。`goal_x/goal_y` 是 **ENU 坐标**，不再是 FAST-LIO `map` 系相对量。
> 设计、参数与限制见 **[../docs/ENU_B2.md](../docs/ENU_B2.md)**。
>
> **V2（2026-11-30）**：`odom_relay.py` / `odom_math.py` / `a3de_odom` 已删除。
> 位姿与局部图来自 `fast_lio`：`/lio/odometry`、`/lio/local_map`、TF
> `map→lio_body→base_link`。下方提到"指令级里程计/`/odom`"的段落是 V1 历史，
> 新架构见 **[../docs/A3DE_FASTLIO_MIGRATION.md](../docs/A3DE_FASTLIO_MIGRATION.md)**。

本包**不依赖 Gazebo**：车上工作区只需要 `a3d_nav` + `fast_lio` + `a3de_deploy`
（以及 Livox 驱动）。仿真用的 `ugv_gazebo` / `livox_mid360_sim` / `ugv_description`
不需要装到车上。

```
src/a3de_deploy/
├── CMakeLists.txt / package.xml
├── launch/a3de_robot.launch.py     # 实车全部节点
├── config/robot.yaml               # 实车参数（仿真参数的覆盖层）
├── a3de_deploy/
│   ├── preflight.py                # 上电自检（LIO/局部图/串口）
│   └── bench_turn.py               # 车上转向增益标定（读 /lio/odometry）
├── scripts/a3de_{preflight,bench_turn}
├── systemd/a3de.service            # 开机自启
├── systemd/a3de-preflight.service  # 开机自检（不驱动）
├── udev/99-a3de-lower.rules        # /dev/a3de_lower 固定名
└── test/test_config.py
```

---

## 0. 一页速查

```bash
# 车上工作区
mkdir -p ~/a3de_ws/src && cd ~/a3de_ws/src && git clone <repo> a3de
cd ~/a3de_ws && colcon build --packages-up-to a3d_nav fast_lio a3de_deploy
source install/setup.bash

# 1) 驱动（另开）：Livox Mid-360，PointCloud2 输出
ros2 launch livox_ros_driver2 msg_MID360_launch.py   # xfer_format:=1

# 2) 自检（不驱动车轮）
ros2 run a3de_deploy a3de_preflight

# 3) 标定（车轮会转，周围留 1.5 m）
ros2 run a3de_deploy a3de_bench_turn

# 4) 跑任务
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8.0 goal_y:=0.0
```

---

## 1. 硬件与接线

| 部件 | 型号 / 规格 | 接口 | 备注 |
| --- | --- | --- | --- |
| 计算单元 | RK3588 / Jetson 等 arm64 板 | — | Ubuntu 24.04 + ROS 2 Jazzy 最省事 |
| 下位机 | STM32F407 + Hiwonder RRC | **UART1，115200 8N1**，板载 TTL Type-C | 若用 USB 转串口，见 §3 的 udev |
| 激光雷达 | Livox Mid-360 | 以太网（UDP） | 驱动给 `PointCloud2`（`xfer_format:=1`）与 `/livox/imu` |
| 供电 | 12 V（底盘）→ 板 5 V/12 V | — | 雷达单独 12 V，注意共地 |
| 急停 | 硬件急停或遥控器 | — | **必须能在软件之外切断履带输出** |

安装几何（与仿真一致，用于论文中的参数表）：

| 项 | 值 |
| --- | --- |
| 车体 | 190 × 280 × 100 mm，约 1.84 kg |
| 履带 | 中心距 **150 mm**，带宽 40 mm，轮径 **50 mm**，接地长 130 mm |
| 雷达 | 光学中心离地 **195 mm**，**前倾 5°**（`r_min=1.0 m` 依赖这个倾角） |
| 限速 | 左 2.0 / 右 1.9 rps ≈ 0.314 / 0.298 m/s；`v_max=0.26` 留裕度 |

接线检查三条：
1. 串口 `tx/rx` 交叉、`gnd` 共地；
2. 雷达与板在同一网段（`ping 192.168.1.1xx`），`/livox/lidar` 有数据；
3. 急停按下时履带**不转**（先做这一步再上算法）。

---

## 2. 板端环境

```bash
# 1) ROS 2（推荐 Jazzy / 24.04；与开发机 Lyrical 的差异只在 Gazebo，本包无关）
sudo apt install ros-${ROS_DISTRO}-ros-base python3-colcon-common-extensions \
                 python3-numpy python3-yaml python3-serial

# 2) 编译依赖
sudo apt install ros-${ROS_DISTRO}-ament-cmake-python ros-${ROS_DISTRO}-ament-cmake-pytest

# 3) Livox 驱动（按官方 README 编译 livox_ros_driver2，或 apt 源）
```

> 不要在车上装 `ros_gz`：本包与 `a3d_nav` 的运行都不需要它。

---

## 3. 串口与设备名

```bash
# 一次性：权限
sudo usermod -aG dialout $USER        # 重新登录生效

# 固定设备名（避免 ttyUSB 编号随开机顺序变化）
sudo install -m 644 udev/99-a3de-lower.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/a3de_lower                 # -> ttyUSBx
```

`99-a3de-lower.rules` 里默认是 CH340（`1a86:7523`）；用 `lsusb` 或
`udevadm info -a -n /dev/ttyUSB0` 确认后改成你的桥接芯片。

---

## 4. 编译

```bash
cd ~/a3de_ws
colcon build --packages-up-to a3d_nav fast_lio a3de_deploy \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select a3de_deploy && colcon test-result --verbose
```

`a3de_deploy` 的两个测试是有意加的护栏：

- `test_config.py`：`robot.yaml` 必须用 `/**` 通配键（**这一条是仿真里踩过的坑**：
  精确节点名会让 launch 的所有覆盖静默失效）、必填参数齐全、`v_max` 不超过履带
  上限、扫描角/速率/超时自洽。

---

## 5. 上电自检

preflight / bench 直接打开 UART（`--port /dev/a3de_lower`），所以 **必须让
`lower_bridge` 先别启动**：用 `dry_run:=true` 起 LIO + A3D，再跑自检。

```bash
# 终端 1：只起算法，不接串口
ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true goal_x:=8

# 终端 2：自检（不驱动车轮）；--drive 会让车原地转 3 s
ros2 run a3de_deploy a3de_preflight --port /dev/a3de_lower
ros2 run a3de_deploy a3de_preflight --drive
```

```
================ A3D-E preflight ================
[PASS] imu    200 Hz, |a|=9.79
[PASS] cloud  10.0 Hz
[PASS] lio    odom 10.0 Hz, map 5.0 Hz
[PASS] tf     map->base_link ok
[PASS] planner NAVIGATE, fr1=10.0 Hz, pred_err=2 cm, map=18432
[PASS] time   -18 ms (stamp vs system clock)
[PASS] gnss   10.0 Hz, status=0
[PASS] lower  STATUS state=idle yaw=0.0 ready=1 ...
================================================
RESULT: PASS
```

| 项 | 判据 | 不通过时先查 |
| --- | --- | --- |
| `imu` | ≥150 Hz，`\|a\|`≈9.8 | 驱动是否发布 `/livox/imu`；雷达供电 |
| `cloud` | ≥7 Hz | `xfer_format` 是否为 1；话题名是否 `cloud_topic` |
| `lio` | odom ≥5 Hz（目标 10）、局部图 ≥3 Hz、协方差非零 | FAST-LIO 是否完成初始化/更新；CPU 是否过载 |
| `tf` | `map → base_link` 可查；`lio_body` 可选 | FAST-LIO 是否在发 TF；静态外参 |
| `planner` | `/a3d/status` 有、`pose_predict` 开、`fr1≥2 Hz`、`pred_err<50 cm` | A3D 是否在跑；LIO 是否出图；递推比例是否需要标定 |
| `time` | LIO 时间戳与系统钟差 <0.5 s | 雷达/驱动是否用未同步的 LiDAR 时间；NTP |
| `gnss` | `/gnss/fix` ≥5 Hz 且 status≥0 | 天线、串口/网口、`use_gnss_goal` |
| `lower` | `?` 2 s 内回 `STATUS`/`READY`（直接串口） | 串口线序、波特率、`/dev/a3de_lower`；bridge 是否占着端口 |
| `drive` | 3 s 内 yaw 变化 >10° | 下位机是否接受 `V`；否则用 `control_mode:=actions` |

退出码 0/1，可直接给 systemd 用。

---

## 6. 首次标定（**上新传感器/换车必做**）

### 6.1 转向增益 `predict_w_scale`

```bash
ros2 run a3de_deploy a3de_bench_turn --pose-topic /lio/odometry
```

它在原地分别给 `w=+0.2 / +0.4 / −0.4 rad/s` 各 4 s，用 **IMU** 测实际角速度：

```
| case | cmd w | track L/R [rps] | w_measured | gain |
| spin w=0.40 | +0.40 | -0.19/+0.19 | +0.402 | 1.00 |
```

- `gain ≈ 1.00`：`predict_w_scale: 1.0` 留在 `robot.yaml`；
- 若 `gain = 1.25`（实车比指令多转 25%）：`robot.yaml` 里
  `predict_w_scale: 1.25`。它只作用于**锚点之间的递推**，不改变 A3D 的指令，
  也不影响 LIO 的绝对位姿；每个 LIO 帧都会把误差清掉。

> **为什么必须先在实车上测**：仿真里这一项曾经是 **2.00**（`steering_efficiency=0.5`
> 把 `B/η` 算进了指令换算），导致所有实验都在"转两倍"的车体上跑；改成 1.0 后
> 仿真偏航增益才回到 1.00。实车若把 `V` 当履带 rps 用，理论上也是 1.00，但**打滑、
> 履带张紧、地面材质都会改变它**，必须实测。

### 6.2 前进尺度 `predict_v_scale`

`bench_turn` 在转向测试后会自动跑 4 s 直线（`v=0.15 m/s`）并从 `/lio/odometry`
量位移，直接给出 `predict_v_scale`。也可以人工用 2 m 直线复核：

```
predict_v_scale = 实测位移 / (v_cmd × 时间)
```

打滑的地面（草地、沙地）会明显小于 1。写入 `robot.yaml` 的 `predict_v_scale`。

### 6.3 IMU 零偏

车静止 30 s，看 `/livox/imu` 的 `angular_velocity.z` 均值，若 >0.005 rad/s，
说明 QMI8658/Livox 零偏较大；A3D 的 `theta_lpf=0.6` 能压住一部分，但长跑前
建议在下位机或驱动侧做零偏标定。

---

## 7. 运行

```bash
# 默认：direct V 直控 + FAST-LIO 紧耦合里程计 + 启动 360° 扫描
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8.0 goal_y:=0.0

# 只跑算法不接串口（台架/回放）
ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true

# 老固件只支持 F/L/R 动作
ros2 launch a3de_deploy a3de_robot.launch.py control_mode:=actions

# 记录（另开）
ros2 bag record -o ~/.ros/bags/$(date +%H%M) \
  /livox/lidar /livox/imu /lio/odometry /lio/local_map /gnss/fix \
  /odom_enu /enu/local_map /gnss/align \
  /a3d/motion_setpoint /a3d/status /a3d_e/status
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `goal_x` / `goal_y` | 8 / 0 | **ENU** 下的目标（不是经纬度） |
| `gnss_ref_mode` | `first` | `first`=首个 fix 为 ENU 原点；`fixed`=用 `gnss_ref_lat/lon` |
| `gnss_sigma` | 1.5 | 无 covariance 时的 GNSS 水平 σ [m] |
| `gnss_update_hz` | 1.0 | GNSS/EKF 低频更新 |
| `initial_psi` | 0.0 | map→ENU 初始旋转 [rad] |
| `auto_align` | false | 可选：5 m 后拟合 ψ |
| `port` | `/dev/a3de_lower` | UART1 |
| `v_max` | 0.26 | 上限 0.298，别顶满 |
| `cloud_topic` | `/livox/lidar` | 驱动 `xfer_format:=1` 的 PointCloud2 |
| `dry_run` | false | 不启动 `lower_bridge` |
| `control_mode` | `direct` | `direct`=`V,<l>,<r>`；`actions`=`F/B/L/R` |
| `scan` | true | 启动前与每次逃逸前的 360° 扫描 |
| `startup_spin` | false | 下位机 `L,90×4` 旧自转，默认关（交给节点级 scan） |

输出：`/cmd_vel`（velocity 模式）、`/a3d/motion_setpoint`、`/a3d/status`、
`/a3d_e/status`、`~/.ros/a3de/run.csv`（20 Hz 全量）、`~/.ros/a3de/escape.csv`
（逃逸状态机逐帧，含 `level`）。

---

## 8. 安全

1. **急停优先**：任何一次试跑前确认硬件急停可用；软件侧 `Ctrl-C` 会触发
   `lower_bridge` 的 `S`（停）与 setpoint 超时（0.5 s）。
2. **限速**：`v_max ≤ 0.26`、`max_yaw_rate=0.6`；V 模式下 bridge 还会按
   2.0/1.9 rps 二次限幅。
3. **净空**：启动扫描与逃逸前扫描都会**原地转 360°**，需要约 0.25 m 半径净空；
   空间不够时 `scan:=false`（并接受后向点云缺失）。
4. **失联**：`command_timeout=0.4 s` 无新指令 → 里程计归零；bridge 0.5 s 无
   setpoint → 发 `S`；下位机自身 60 s 无 `V` 自动停。
5. **首次测试**：把车架起（履带悬空）先跑 `control_mode:=direct` 的 5 s 前进，
   确认方向和 `V` 被接受，再落地。

---

## 9. 开机自启

一条命令完成 udev + systemd（先 dry-run 看它要做什么）：

```bash
# 在工作区根目录
./src/a3de_deploy/scripts/install_on_robot.sh              # 打印计划
./src/a3de_deploy/scripts/install_on_robot.sh --apply      # 真正安装（sudo）
# 自定义：USER_NAME=rover WS=/home/rover/a3de_ws ... --apply
```

它会：装 `/dev/a3de_lower` 的 udev 规则 → 重载 udev → 把 service 里的
`User=` 和路径替换成你的实际值 → 写进 `/etc/systemd/system/` → `enable`。

```bash
journalctl -u a3de -f          # 看运行日志
systemctl status a3de
systemctl stop a3de            # 停（会先发 S 停车）
```

---

## 10. 排障

| 现象 | 原因 / 处理 |
| --- | --- |
| `lower` 自检 FAIL，串口无回复 | 波特率不是 115200；tx/rx 反；固件未上电；`/dev/a3de_lower` 指向错设备 |
| 车不动但 `/a3d/motion_setpoint` 有输出 | 固件不支持 `V` → 改 `control_mode:=actions`；或 bridge 没收到 `READY`（看 `ros2 topic echo /lower/reply`） |
| 原地转但方向相反 | `V` 的左右 rps 顺序与固件约定相反：把 `lower_bridge` 的 `max_rps_left/right` 对调或串口线序检查 |
| 走一段后偏离 | `w_scale`/`v_scale` 未标定；IMU 零偏；地面打滑 |
| 一开始就往墙上撞 | `goal_x/goal_y` 用了仿真坐标；实车目标是 ENU 坐标，检查 `gnss_ref_mode/initial_psi` |
| `/lio/odometry` 跳变 | 检查是否残留旧的 bridge/odom 发布者（`./runs/kill_stack.sh`） |
| 启动扫描转不完 | `scan_timeout=60` 内没转够 360°：提高下位机 `V` 转向能力或 `scan_rate` |
| A3D 频繁 ESCAPE | `vp_progress_radius/frames` 对慢速车太紧（已放宽到 1.0 m/10 s）；或 `w_scale` 没标定导致绕圈 |

---

## 11. 未闭环项（实车必须补的三件事）

按重要性排序，接口都已经隔离好，替换时不需要动 A3D 算法：

1. **初始 map→ENU 航向**。单点 GNSS 无法在静止时测航向；默认用 `initial_psi`
   （把车摆在已知朝向），或直行/转弯后用 `auto_align:=true` 估。上车前先看
   `/gnss/align` 的 `health=GOOD`、`d2` 大多 <9。
2. **全局建图/回环**。ENU 里程计已把长程漂移压到米级，但没有全局图/回环；
   后续可用 `/odom_enu` 拼关键帧局部图，再在位姿图上做回环。
3. **下位机电流/堵转反馈**。D2（位置停滞）默认关闭就是因为它分不清"卡住"和"慢"；
   有电流后可以打开并加"机械卡阻 → 直接 ABORT"的判据。

---

## 12. 与仿真的差异（读一遍再解释数据）

| 项 | 仿真 | 实车 | 影响 |
| --- | --- | --- | --- |
| 转向增益 | 已标定为 1.00（原来是 2.00 的 bug） | 未知，需 `a3de_bench_turn` | 直接把 A3D 的纯追踪调参搬过去前**必须**测 |
| 速度执行 | 精确 1.00 | 打滑 → <1 | 长距离偏慢，靠 `v_scale` 补偿里程计 |
| 动作量化 | `V` 连续 30 Hz | `direct` 需固件支持；`actions` 是 1–6°/15–50 mm 小步 | actions 模式平均速度只有 0.08–0.1 m/s，是协议限制 |
| 时延 | 0 | 115200 波特率 + 10 ms 主循环，`DONE` 往返几十 ms | `control_rate_hz=20` 仍够，但 ESCAPE 更慢 |
| 地图 | Gazebo 高度图 | 真实地形 + 打滑 | `icp_mode=z`（仿真是 none） |
| 逃逸预算 | 300 s | `max_escape_time=420`（车更慢） | 见 `robot.yaml` |

---

## 13. 文件清单

| 文件 | 作用 |
| --- | --- |
| `launch/a3de_robot.launch.py` | 实车节点编排（FAST-LIO + A3D-E + bridge） |
| `config/robot.yaml` | 实车参数覆盖层（`/**` 通配键） |
| `a3de_deploy/preflight.py` | 上电自检（可给 systemd 当门禁） |
| `a3de_deploy/bench_turn.py` | 车上转向增益标定 |
| `systemd/*.service` | 开机自启 / 开机自检 |
| `udev/99-a3de-lower.rules` | `/dev/a3de_lower` 固定名 |
| `test/test_odom.py`、`test/test_config.py` | 积分/差速与参数护栏 |
| `../a3d_nav/` | A3D 七模块 + A3D-E（本包只做编排，不改算法） |
| `../../docs/LOWER_INTEGRATION.md` | 下位机协议、参数、历史验证 |
| `../../docs/ARM_DEPLOY.md` | 板卡环境与迁移细节 |
