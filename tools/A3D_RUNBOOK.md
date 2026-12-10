# A3D 机器人启动与测试说明（RK3588）

## ⚠️ 散热警告（实测）
RK3588 跑「雷达 + A3D」约 **80-84°C**（85°C 会触发保护重启）。
- 每次启动前确认：`for p in /sys/devices/system/cpu/cpufreq/policy*; do echo schedutil > $p/scaling_governor; done`（需 sudo）
- 风扇拉满：`sudo sh -c 'echo 255 > /sys/class/hwmon/hwmon8/pwm1'`
- **不要跑 `ros2 topic hz` 探测**（每次探测都新建节点，明显加热）
- 用日志判断状态，不要用 topic 探测
- 测 10 分钟就停一会儿

## 一、机器人端（板子上）

### 1. 前置检查
```bash
# 串口（下位机 + GNSS）
ls -l /dev/ttyACM0 /dev/ttyUSB0
# 雷达网络
ip -4 -br addr show eth0 | grep 192.168.1.5
ping -c2 192.168.1.176
```
两个串口都要存在，否则先查 USB 线和供电（brltty 抢 CH340 时：`sudo ./fix_lower_uart.sh`）。

### 2. 分步启动（每步看完日志再下一步）
```bash
source ~/work_space_A3DE/env_ros.sh    # 新终端已自动 source

# ① 雷达（约 48-50°C）
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
#   日志应出现 "livox/lidar publish use PointCloud2 format"

# ② 静态 TF（必须有，否则 A3D 报 livox_frame 不存在）
ros2 run tf2_ros static_transform_publisher \
  --frame-id base_link --child-frame-id livox_frame --z 0.15

# ③ GNSS → /gnss/fix + /gnss/status
ros2 run a3d_nav gnss_fix --ros-args -p port:=/dev/ttyUSB0

# ④ 里程计（GNSS+IMU，GNSS 失效自动退回 IMU+履带）→ /odom
ros2 run a3d_nav a3d_odom

# ⑤ 底盘桥（/cmd_vel → STM32 ASCII，角度已改整数）
ros2 run a3d_nav lower_bridge --ros-args \
  -p transport:=serial -p port:=/dev/ttyACM0 -p baud:=115200
#   日志应出现 "startup spin done; A3D navigation may start"

# ⑥ A3D 导航（约 +10°C，60-65°C 属正常）
#   参数文件现在是必须的：/** 键、非对称稳定域 20/12/10、flatness 0.92、
#   distance 保留窗口、failure_* 看门狗、require_goal 门控都在里面。
ros2 run a3d_nav a3d_node --ros-args \
  --params-file "$(ros2 pkg prefix a3d_nav)/share/a3d_nav/config/a3d_params.yaml" \
  -p cloud_topic:=/livox/lidar -p odom_topic:=/odom -p startup_spin:=true
```

**判断是否正常**（看 ⑥ 的日志，不用 topic 探测）：
```
A3D ready: ... stability=+20/-12/10deg flat>=0.92 require_goal=True   ← 参数吃到了
state=WAIT_GOAL      ← 正常：还没下发 /goal_pose，车不动（安全）
state=SPINUP         ← 正常：等 lower_bridge 的 360° 自转结束
state=NAVIGATE best=3 theta=+45.0deg vR=0.68 map=4561 icp=0.14       ← 正常
state=STALLED  best=-1 (且一直不变化)                                 ← 无可行方向
state=RECOVER        ← 自愈中：停车 → 清局部图 → 原地转一圈补图（见四·八）
state=FAILED         ← 自愈 recover_max 次仍失败，真停车
```
- **没有 `/goal_pose` 就不会动**：`require_goal: true`，状态停在 `WAIT_GOAL`。
  以前没下发成功时车会自己往默认目标（22 m）跑，现在不会。
- `STALLED` 初始几秒正常；长时间 `best=-1` 说明周围被判定为不可通行或底盘没动
- 架空时轮子空转、里程计不动，A3D 会反复 `STALLED`，**属正常**
- `RECOVER` 是**自动**的，不用管：它自己停车、清图、转一圈、继续跑（详见四·八）
- `FAILED` 后车会保持停车（进程不退，CSV/状态仍可看）。想继续：重新下发目标
  （`on_goal` 会把看门狗计时器清掉），或点「清空地图」（会复位失败状态），
  或调大 `failure_grace/failure_window` / 调高 `recover_max`

### 3. 推给 PC（可选，另开终端）
```bash
# 状态（GNSS/底盘/停机）
python3 ~/work_space_A3DE/web_ui.py --push-to http://<PC的IP>:8099/push

# 点云 + 24 扇区面板 + GNSS 经纬度
ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 --rate-div 1
```

## 二、PC 端（Windows）

```powershell
pip install numpy
python a3d_pc_win.py            # 打印本机 IP，浏览器 http://127.0.0.1:8099/
```

若用热点方案：
```bash
sudo ~/work_space_A3DE/start_hotspot.sh    # SSID A3D-ROBOT / 密码 a3d12345 / 板子 10.42.0.1
```
PC 连上后 IP 一般是 `10.42.0.2` 或 `10.42.0.149`，用 `ipconfig` 确认。

**页面从上到下**：
1. 紧急停机按钮 + GNSS 状态 + 底盘状态
2. **任务手动启停**（▶ 启动 / ■ 停止 + 状态 / 目标；详见第四节）
3. **ROSBAG 录制**（● 录制 / ■ 停止录制 + 时长/话题数/大小；详见第四节·六）
4. 3D 点云（拖拽旋转/滚轮缩放/保存 PCD）
5. **A3D 24 相位势场**（极坐标：红=阻挡/黄=可通行/绿=畅通）+ theta/vR/dist
6. **A3DE 状态机**（state 大字 + 原始串）
7. **GNSS 搜星与连接**（定位解/卫星数/HDOP/经纬度）
8. **GNSS 导航图**（轨迹折线 + 机器人 + 目标点；填经纬度 → 前往目标）

> 原来的「Nav2 俯视图」已经没有了 —— Nav2 和 2D 建图整条链路都已删除，
> 现在只有「目标点导航」，由 A3D 自己完成（没有自主探索）。
>
> 页面里「清空地图 local-map」框是搬运/挪车后的一键清图（详见第四节·七）。

## 三、下发 GNSS 目标点
页面上「GNSS 导航图」栏填入**目标纬度 / 目标经度** → 点「➤ 前往目标」
→ PC 换算成相对原点（首个定位点）的米 → 板子 `/goto` → A3D 的 `/goal_pose` → 导航

**页面会明确告诉你到底通没通**：
| 提示 | 含义 |
|---|---|
| `✔ 已下发目标 (x, y) m，A3D 已确认收到` | 闭环成功：A3D 的 `/a3d/status` 回显了同样的 goal |
| `⚠ 已发送目标…但没收到 A3D 回显` | A3D 没吃到：多半 `a3d_node` 没跑 / 没出状态 |
| `✘ 下发失败: …` | 板端 ROS 监控节点没起来（用了 `--no-lidar` 或没 source ROS） |

下发目标时若停机闩锁还在，板端会**自动解锁**（否则车不会动），返回消息里会注明。

排查记录的旧坑（已修，别再退回去）：
- 旧的 `ros2 topic pub --once` 发完就退出，撞上发现竞态可能丢消息；而且
  `stdout/stderr` 全进 DEVNULL，失败完全不可见，日志却照样打印「已下发目标」。
  现在 `tools/web_ui.py` 里常驻一个 `/goal_pose` 发布器（`publish_goal`）。
- A3D 的 `/a3d/status` 现在带 `goal` 字段，就是用来做这个回显确认的。
- 验证 A3D 有没有收到，最快：`grep 'new goal' .a3d_run/a3d.log`。
  实测某次这里是 **0 次**，而 A3D 一直在跑默认目标 `goal=(25.0,0.0)` ——
  看着像「无目的地探索」，其实是目标根本没送到。

## 四、紧急停机 / 任务手动启停

### 紧急停机（红色大按钮）
页面红色大按钮 → PC → 板子 `/estop` → 写串口 `S` + 触碰 `~/work_space_A3DE/.estop` 闩锁
→ **`lower_bridge` 会读这个闩锁并停止底盘**（已实现，见下）

### 任务手动启停（绿色 ▶ / 橙色 ■ 两个按钮）
本项目**只做目标点导航，没有自主探索**。这两个按钮就只管停机闩锁：

| 按钮 | 做了什么 | 结果 |
|---|---|---|
| **▶ 启动** | 删除 `.estop` 闩锁 | 解除停机，A3D 按当前目标继续导航 |
| **■ 停止** | 写 `.estop` 闩锁 + 发 `S` | 车停下（且不会自己再走） |

**为什么「停止」必须拉闩锁**：A3D 是反应式控制器，会一直往 `/a3d/motion_setpoint`
发速度，光让谁"别再发目标"是停不住的。现在 `lower_bridge.tick()` 每 200 ms
检查一次闩锁，闩锁在就只发 `S`、不发 `V/L/R`，并且**无需重启**：
删掉 `.estop`（或点「启动」）立刻恢复运动。

实测（sim transport + lower_emulator）：
```
闩锁存在  → 只有 data: S
删掉闩锁  → data: V,0.764,0.764   （运动恢复）
```

页面「状态 / 目标」一栏显示：`运行中 · 目标 (x, y) m` / `已停止（停机闩锁中）`。

> **没有目标时车不会乱跑**：`a3d_node` 的默认目标已改成 `(0,0)`（原来是 `(25,0)`）。
> 以前没下发成功目标时，A3D 会自己奔着 25 m 外跑，现场看着就像"无目的地探索"。
> 现在没有 `/goal_pose` 就一直 `state=ARRIVED` 原地待命。
>
> 下发目标时如果闩锁还在，`/goto` 会**自动解锁**并在返回消息里说明。

## 四·五、Nav2 / 2D 建图 / 自主探索 都已移除（2026-11）

本项目定位收敛为：**FAST-LIO 雷达 → A3D 目标点导航 → 底盘**，没有自主探索。

删除的文件（源码 + install 都已清）：
- Nav2：`launch/nav2_light.launch.py`、`config/nav2_params.yaml`
- 2D 建图：`launch/nav.launch.py`、`config/pc2scan.yaml`、`config/slam_toolbox.yaml`
- 自主探索：`scripts/explore_return.py`
- `package.xml` 里的 `nav2_msgs` / `nav2_bringup` / `slam_toolbox` /
  `pointcloud_to_laserscan` 依赖也一起去掉了

导航链路现在只有一条：
```
雷达 → FAST-LIO(可选) → A3D(24 扇区势场) → /a3d/motion_setpoint → lower_bridge → STM32
```
- `./run_a3d.sh` 是唯一的启动入口
- `./run_stack.sh` 已废弃，只做转发（它原来那套 Nav2 五步流程不复存在）
- 目标下发：PC → `/goto` → `/goal_pose` → A3D
- `src/a3d_nav` 就是 Host_Computer 分支那份 A3D 实现（代码默认值与该分支
  `config/a3d_params.yaml` 逐项一致），没有另写导航策略

## 四·六、ROSBAG 录制（PC 页面「录制 / 停止录制」）

页面「ROSBAG 录制」框里两个按钮：**● 录制** / **■ 停止录制**，
点一下就在**板子**上起 `ros2 bag record`，录到 `~/work_space_A3DE/bags/<时间戳>/`。
页面实时显示 `录制中 mm:ss`、话题数、大小；停止后提示时长与大小。

录制内容（启动时自动按"当前真存在的话题"过滤，不存在的跳过并记进日志）：

| 类别 | 话题 |
|---|---|
| 点云 / IMU | `/livox/lidar`、`/livox/imu`、`/cloud_registered`（FAST-LIO 起了才有） |
| **SS-Map** | `/a3d/ssmap` ← 新增：A3D 局部 2.5D 高程面（PointCloud2，默认 2 Hz） |
| **A3D 势场/决策** | `/a3d/status`（state/theta/v_ratio/h[24]/flatness/candidates/goal/位姿）、`/a3d/sectors`（24 扇区势场原始值）、`/a3d/theta`、`/a3d/v_ratio`、`/a3d/markers` |
| 位姿/控制 | `/odom`、`/tf`、`/tf_static`、`/a3d/motion_setpoint`、`/cmd_vel` |
| GNSS | `/gnss/fix`、`/gnss/status` |

**时间戳**：rosbag2 对每条消息都存两套时间——消息自身 `header.stamp`
和记录时刻（`ros2 bag info` 里的 Start/End 精确到纳秒），足够做离线对齐。

目录结构（整包拷走即可分析）：
```
bags/a3d_20261121_180719/
├── bag/                 ← bag_0.db3 + metadata.yaml（rosbag2 本体）
├── meta.json            ← 录了什么话题、跳过了什么、创建时间、录制时磁盘余量
└── record.log           ← ros2 bag record 自己的输出
```
读取：
```bash
ros2 bag info  bags/a3d_20261121_180719/bag         # 话题 + 帧数 + 时长
ros2 bag play  bags/a3d_20261121_180719/bag
```

注意：
- 体积估算：点云 10 Hz 约 **4 MB/s ≈ 240 MB/分钟**；磁盘剩余 < 2 GB 时拒绝开始。
- 停止是发 SIGINT 让 rosbag2 正常收尾（写 metadata.yaml）。`web_ui.py`
  退出前若还在录，会自动先停再退，避免留下没元数据的坏包。
- `drive_mode: angle` 时 A3D 不发 `/cmd_vel`，所以该话题会是 0 帧，
  实际速度看 `/a3d/motion_setpoint`。
- SS-Map 发布频率可调：`a3d_node` 参数 `ssmap_publish_hz`（默认 2.0，0=关闭）。

### 四·六·一、录完怎么留档（实验目录约定）

bag 本身**不进 git**（一条 10 分钟的点云包就 1–2 GB）。进 git 的是**可复算的诊断子集**：

```bash
source /opt/ros/humble/setup.bash
cd experiments/<日期>_<场景>
python3 analysis/export_csv.py ../../../bags data/csv   # bag → CSV（点云只留统计量）
python3 analysis/summarize.py                           # → data/summary.json|md
python3 analysis/make_figures.py                        # → figures/fig1..5
```

然后在 `README.md` 里写清：测试条件、**原始 bag 路径 + sha256**（可选再打一个 zip）、
截图对应哪条包、结论摘要；把论证放进 `ANALYSIS.md`。现成模板见仓库里的 `experiments/2026-12-10_bench_v3/`（README + ANALYSIS + analysis/）。

两个实测踩过的坑：

- **边跑页面边录包会掉 IMU**：2026-12-10 的 bag2 里 `/livox/imu` 只有 31.6 Hz
  （单跑时是 199.9 Hz），`yaw=fused` 会跟着降级。怀疑数据质量时先看这个话题的帧率。
- **不同代码版本的 `psi` 不同**：15:28 之前的包 `psi≈0`，之后是启动朝向协议 `psi=+90°`。
  跨版本对比轨迹/距离时先换算，否则会得出「车转错方向」的假结论。

## 四·七、定位健康度与搬运清图（2026-11 新增）

### 定位：`/odom/status` 一句话看懂

`a3d_odom` 每秒发一条 `/odom/status`（JSON）。它现在是
「履带指令 + IMU 陀螺」做骨架、GNSS 只做**带门控的慢速绝对观测**：

```bash
ros2 topic echo /odom/status --once --field data
```

| 字段 | 含义 | 正常 |
|---|---|---|
| `gnss.state` | `ok` / `degraded` / `lost` | 跑起来并出了 1 m 后应为 `ok` |
| `gnss.aligned` / `offset_deg` | ENU→odom 航向偏置是否定标 / 值 | 走出 1 m 后 `true` |
| `gnss.sats` / `hdop` | 质量门控输入（要求 `sats>=8`、`hdop<=1.5`） | 户外 ≥ 10 颗 |
| `gnss.jumps` | 被「跳变拒绝」的次数（单帧 > 2 m） | 树荫/墙边会增长，正常 |
| `gnss.rejected` / `used` | 被拒 / 被采纳的 fix 数 | `used` 应持续增长 |
| `gnss.last_pull` | 上一次位置修正量 [m]（有死区 + 单次限幅 0.35 m） | 不该出现大幅跳变 |
| `cmd_src` | 当前速度来源：`setpoint`（angle 模式）/`cmd_vel`/`idle` | 走起来是 `setpoint` |
| `motion.blocked` | **指令 vs IMU 二重确认**：`true` = 下了速度但 IMU 说车没动，`/odom` 位移按 0 处理 | 正常行驶为 `false` |
| `motion.reason` | `turn_no_response`（要它转但它没转）/ `no_motion_evidence`（要它走但加速度计毫无证据） | 空串 |
| `motion.slip_suspect` | 抖动大但位移没证据 → 疑似履带空转/打滑（**不冻结**，只提示） | `false` |

**这套为什么能治「画龙」**（旧实现的三个坑，已修）：
1. angle 模式下 A3D 只发 `/a3d/motion_setpoint`，旧 `a3d_odom` 只订 `/cmd_vel`
   → `twist.linear.x` 恒 0；现在 `setpoint` 是主速度源；
2. GNSS 原先是 `x += (de-x)*0.15` 无条件硬拉回，多径 3-5 m 一帧就把位姿拽走；
   现在质量门控 + 跳变拒绝 + 死区 + 单次限幅，连续拒绝直接停拉（`degraded`）；
3. 位置用东/北、航向从 0 起 → 两者不在同一坐标系；现在用「走出 1 m 的航迹角
   − 同时刻 IMU yaw」定标一个固定偏置，再把 ENU 旋进 odom。

**位置是按「指令速度」推算的**，所以额外加了一层「指令 vs IMU」的二重确认：
指令要求以 `w` 转，但陀螺实测远小于指令；或指令要求走，但水平加速度低通与
高频抖动都接近 0 —— 连续 2 s 就判定「原地不动」，这一帧的位移按 0 算。
这样车顶在墙上时 `/odom` 不会继续前进，A3D 的看门狗（10 s 位移 < 0.5 m）
才有机会触发。

> 已知限制 1：Mid-360 内置 IMU **没有磁力计**，长时航向仍会漂；GNSS 长时间
> 丢失后绝对位置也只能靠履带推算。要更强就得接 `robot_localization` EKF 或
> LIO，见 `里程计方案交接手册.md` 的 B/C 方案。
> 已知限制 2：**履带空转打滑**加速度计分辨不了（打滑的振动和正常行驶一样大），
> 这种只会标 `slip_suspect`，不冻结。要真正识别打滑需要下位机 `T` 遥测
> （编码器实测 rps）做对照，那是交接手册里的中期/长期方案。

### 搬运 / 挪车之后必须「清空地图」

轮子不转时 `/odom` 不动，`local_map` 仍保留**旧位置**的点云；等 GNSS 把位姿
拉到新位置后，新旧点云叠加 → 幽灵墙/幽灵台阶 → ICP 拉偏、A3D 误判。
**现场流程**：

```
停车 → 搬运 → 就位/上电 → 等 GNSS fix（看 /odom/status 的 gnss.state=ok）
   → PC 页面点「🗑 清空地图」→ 原地 360° 自转（可选，重建初始地图）→ 导航
```

* 按钮在 PC 页面「清空地图 local-map」框里，**有二次确认**，与急停/录制同一屏。
* 板端接口：`/a3d/clear_map`（`std_srvs/Trigger`）+ `/a3d/map_cleared` 事件（进 bag）。
* **只清**地图与 A3D 内部状态；**不动** `/odom`、GNSS 原点、`/goal_pose`、bag 文件。
* 安全门控（板端做，不靠网页）：
  - 车必须**停稳 1 s**（`|v|<0.05` 且 `|ω|<0.05`），否则返回 `reason=moving`；
  - 正在 360° 扫描时返回 `reason=scanning`；
  - `map_enabled=false` 时返回 `reason=map_disabled`。
* 网页/命令行都能测：
  ```bash
  ros2 service call /a3d/clear_map std_srvs/srv/Trigger "{}"
  # success=True  message='{"ok": true, "cells_before": 20173, "cells_after": 0, ...}'
  curl -sX POST http://<板子IP>:8080/map/clear      # 409=车在动 503=ROS 不可用
  ```
* `web_ui.py` 的 bag 话题表已加 `/a3d/map_cleared`、`/odom/status`。

---

## 四·八、失效自愈与 GNSS 重锚（2026-11-29 室外测试后加）

### 失效自愈：不再"停死"，而是自己转一圈

室外实测发现：**地面被雷达按"环"采样**（195 mm 高、约 1.9° 垂直间隔 → 地面环
半径约 1.1 / 1.35 / 1.77 / 2.5 / 4.5 m），和 1 m 的 A3D cell 长度同量级，
于是每个 cell "要么几百点、要么 0 点"：`valid_cells` 只有 28–46/120、
`h` 中位数 0。可用方向少 → 规划方向在少数扇区之间跳变 → 看门狗判"振荡"。

以前这一判就是**永久 FAILED**，只能人工点「清空地图」才复活。现在改成自愈：

```
看门狗触发 → RECOVER：停车 recover_hold(2s) → （可选）清 local-map
          → 原地 recover_scan_deg(360°) @ 0.6 rad/s 补图
          → 复位看门狗计时器 → 继续 NAVIGATE
连续 recover_max(3) 次仍失败 → 才真 FAILED
```

- 恢复后如果真走远了（`recover_gain_dist`，默认 2 m），恢复计数自动清零。
- 参数都在 `a3d_params.yaml` 的 `recover_*`；`recover_enabled: false` 退回旧行为。
- 状态机会短暂出现 `state=RECOVER`，日志：
  `检测到无效导航（…）→ 第 1/3 次自愈：停车 2s、清局部图、原地 360° 补图`
  → `自愈完成：361° / 12.3s（angle）→ 继续导航`
- 后半球 1–5 m 的地面在 5° 前倾安装下本来就看不见，**转一圈正好把这块补上**，
  所以这个自愈对"挡住/看不清"这类失败特别有效。

### GNSS 门控重锚：换场地/搬车不再锁死

旧的跳变门控以「上一次被接受的 fix」为基准：只要出现一次 >2 m 的位移
（换场地、搬车、长时间无 fix），之后每一帧都会被拒 → **门控永久 degraded**。
室外实测就是这样：`used` 卡在 151，之后 292 帧全被判 jump。

现在：

- 跳变判据改成 **新息**（观测 − 当前推算位姿），车继续走推算也跟着走，
  不会累积成"永远 20 m 远"；
- 连续 `gnss_relocalize_after`（默认 10）帧被拒、且 `sats/hdop` 一直合格
  → 判为搬车/换场地，**接受这次大位移并把位姿直接重锚到 GNSS**（日志
  `GNSS 重锚定 #n：位姿跳到 (x, y)，本次修正 XX m`），`/odom/status` 里
  有 `gnss.reanchors` 与 `gnss.innov` 可查。

离线回放 6 个测试 bag 的效果（同一份数据）：

| 行为 | used | rejected | jumps | 重锚 | 末状态 |
|---|---:|---:|---:|---:|---|
| 旧（对上次接受的 fix 判跳变） | 40 | 236 | 236 | 0 | **degraded（锁死）** |
| 新（新息 + 重锚） | 240 | 40 | 40 | 4 | **ok** |

---

## 四·九、⚠ Livox IMU 不提供姿态（2026-11-29 实车查出的大坑）

**`/livox/imu` 的 `orientation` 恒为 (0,0,0,1)，`orientation_covariance` 全 0。**
Mid-360 的 IMU 只提供角速度与加速度，**没有姿态解算**。任何"拿 IMU 四元数当航向"
的代码在这台车上都会得到恒为 0 的 yaw。实测后果（同一次运行全覆盖）：

| 现象 | 原因 |
|---|---|
| **地图 yaw 全程 0.0°**，而机器人实际转了 360° | `on_cloud` 用 IMU 四元数算航向 → 0，`map.predict()` 一直用 0 插入点云 → **转弯时点云按"没转"落在地图上 = 拼接错乱** |
| 目标方位错 → 车往错方向走，`dist` 越跑越大（70.8→76.2 m） | `bearing = atan2(goal - pose) - yaw`，yaw 恒 0 |
| 自愈的 360° 补图永远 `0° / 45.0s（timeout）` | `ScanController` 累计的是 IMU 航向增量 = 0 |
| 坡度永远读成 0（上坡 flatness 虚高） | `_gravity_up()` 用 IMU 四元数 → 恒 (0,0,1) |

现在：`yaw_source`（默认 `auto`）= IMU 有姿态就用 IMU，**IMU 是无姿态的单位四元数时
自动退回 `/odom`（a3d_odom 的陀螺积分航向）**；`_gravity_up()` 同理退回加速度计。
启动日志会出现一次：

```
[WARN] IMU 不提供姿态（orientation 恒为单位四元数，Livox Mid-360 就是这样）
       → 航向改用 /odom（陀螺积分）。若 /odom 也坏了，检查 a3d_odom。
```

> **验收**：`ros2 topic echo /a3d/status --once --field data | grep yaw`，
> 手动推着车转个身，这个 `yaw` 必须跟着变；不变就是航向源又退化了。
> 想强制用 IMU：`-p yaw_source:=imu`（这台车不建议）。

## 四·十、清图的新行为（2026-11-29 改）

以前 `/a3d/clear_map` **要求车已经停稳 1 s** 才允许清图。实测 14 次请求被拒 13 次
（`reason=moving`）—— 因为 A3D 导航时恒有 `v_min` 巡航速度、自愈时又在转，
用户几乎永远等不到"静止"那一刻。

现在：**服务自己先把 setpoint 连续置零 `clear_hold`（默认 0.4 s）让底盘停下，
然后清 local-map，再自然恢复导航**，不再拒绝。`/a3d/map_cleared` 事件里带
`stopped_for_s`。只有两种情况仍会被拒：

| reason | 含义 |
|---|---|
| `map_disabled` | 板端 `map_enabled=false`，没有地图可清 |
| `scanning` | 正在做启动 360° 扫描（那是在建初始地图，清掉没意义） |

同时修了底盘桥两处（都在实测里踩到）：

- **启动自转分块 180° → 90°**：下位机对 `L,180` 回 `ERR`（`L,90` 正常）；
- **`WARN` 不再当中止**：`WARN YAW fallback encoder` 只是"改用编码器兜底转向"的
  提示，动作还会继续、后面照样来 `DONE`。以前当 ERR 处理，导致自转第一段就被中止；
- **等不到 `READY` 时主动发 `?`**：下位机只在"收到第一条命令之前"每 2 s 补发
  READY（见 `HOST_UART.md`）。被启动预检 / 上一次运行 / 串口助手发过命令后它就
  再也不主动发，桥会永远 `ready=False`（实测：预检发 `?` 之后整套起不来）。

### 四·十一、启动自转不再"一个 ERR 就宣布完成"（2026-11-30 改）

⚠ **这不是 11-29 那条"分块 180→90"能解决的**：11-30 实测 **`L,90` 也被回 `ERR`**，
而旧代码 `_handle_reply` 里 `ERR` 直接 `_finish_spin()` ——
桥立刻 `publish /a3d/startup_spin_done`，A3D 就在**一张初始地图都没建**的情况下开跑：

```
[INFO] spin: L,90.0 (remaining 270.0 deg)
[WARN] lower reply: ERR
[INFO] startup spin done; A3D navigation may start      ← 车其实一转没转
```

现在是四层兜底：

| 层 | 行为 | 参数 |
|---|---|---|
| 1 | 发第一段前先等一拍，让底盘从 `S`/STOP 里站稳 | `startup_spin_settle`（默认 0.3 s）|
| 2 | 某段回 `ERR`/超时 → **原地重试同一段**（不扣角度）| `startup_spin_err_retry`（默认 2 次）|
| 3 | 重试耗尽 → 退回 **`V,<l>,<r>` 开环**把剩余角度转完 | `startup_spin_fallback: direct`（默认）|
| 4 | 退路也没走成 → 照常放行，但**显式告警只转了多少度** | `startup_spin_fallback: none` 可关掉退路 |

另外 `spin_remaining` 改成**收到 `DONE` 才扣减**（以前是发送前就扣，一段失败角度就白扣）。

日志对照：

```
startup spin: 360 deg in 90 deg chunks（先等 0.3s 让底盘稳定）
spin: L,90 (remaining 360 deg)
startup spin done: 360/360 deg; A3D navigation may start          ← 正常
```

失败时看得见（不再静默）：

```
启动自转一段失败（ERR）→ 重试 1/2，剩余 360°
启动自转 L/R 指令连续失败（ERR）→ 改用 V 直控原地转完剩余 360° @ 0.60 rad/s
spin(direct): 360° @ 0.60 rad/s ≈ 10.5s
startup spin done: 360/360 deg; A3D navigation may start
```

```
startup spin done (PARTIAL): 90/360 deg; A3D navigation may start, but the 360 map seed is incomplete
```

> `run_a3d.sh` 判断桥就绪用的是 `grep "navigation may start"`，两种结果都保留了这个子串，
> 所以脚本不受影响。但看到 `PARTIAL` 就说明**初始全景不完整，可选方向会明显变少**，
> 那种情况下去查下位机为什么不接受 `L/R` 指令（用 `slave_uart_test.py` 手发 `L,90` 试）。

#### 下位机固件核对（2026-11-30，`origin/Slave_Computer` @ `f3a7528`）

拉取了下位机分支最新说明书（`HOST_UART.md` / `MOTOR_LIMITS.md` / README），
并在本板做了**只读探测**（只发 `T` / `V,0,0` / `?` / `S`，履带全程不动）：

```
TX 'T'      → TELEM l=-0.000 r=+0.000 sl=+0.000 sr=+0.000 lp=-159 rp=33
TX 'V,0,0'  → OK V 0.000 0.000
TX 'V,0'    → ERR
TX '?'      → STATUS state=0 yaw=27.1 ready=1 yawv=1 age=0 dirv=0
TX 'S'      → OK STOP
```

- ✅ **板上固件已支持 `V,<l>,<r>`（rps）与 `T`（`TELEM` 遥测）**，轮速反馈可用。
- ⚠ **`ERR` 只表示"命令格式错误"**（固件 `host_parse_line()` 里仅 3 处 `printf("ERR")`，
  全是解析失败）。`L,<deg>` 的解析是"取不到数就当 90°、再 `min(360)`"，
  **不存在让 `L,90` 回 `ERR` 的分支** —— 所以 11-30 那次 `L,90 → ERR` 多半是旧固件或半截行，
  不是"角度太大"。**B2 的重试/退路现在是纯安全网，正常不该触发。**
- 低速注意：反馈量化 ≈0.05 rps，起步阈值 0.04 rps，**建议可靠最小 0.10 rps**
  （≈15.7 mm/s）；`0.04~0.10 rps` 是间歇粘滑区，**做轮速里程时这一段必须丢弃**。
- 左右不一致：饱和区左比右快 5%~7% → 直行会缓慢偏航，轮速支路需要**左右两个 scale**。
- `V` 模式 **60 s 无新指令自动停车**（回 `DONE V TIMEOUT`）；本桥的节流是 ≤0.2 s，安全。
- `V,1.0,-1.0` = 左前右后 = 原地顺时针；B2 退路发的 `V,-a,+a` = 左转，与 `L` 同向 ✔。

### 四·十二、清空地图不再改变位姿和目标距离（2026-11-30 改）

以前 `/a3d/clear_map` 和「自愈清图」都会把 A3D 的内部位姿打成 `(0,0)`
（`local_map.clear()` 原地清零 + `self.pose`/`self.map.pose` 是同一个 ndarray +
"先清图再取位姿"的取值顺序错误）。实测后果：

```
t=51.24  state=RECOVER  pose=(-9.481,-8.090)  dist= 4.051   ← 已开到离目标 4 m
t=51.37  state=RECOVER  pose=( 0.000, 0.000)  dist=15.358   ← = |goal|，目标被"瞬移"
```

11-30 已修：**清图只清格子，位姿原样保留**。

- 日志现在带位姿回显：`自愈清图：16469 个 cell（位姿保持 (-9.48, -8.09)）`
- **不要再把"点清空地图"当成"重定位"用** —— 它不会移动位姿、不会移动目标；
  搬车/换场地之后请用 GNSS 重锚（`/odom/status` 里的 `gnss.reanchors`）或重启 A3D。
- 回归测试：`src/a3d_nav/test/test_pose_clear.py`（8 项）。

> ⚠ **V3 起这个语义又变了**：V3 没有 LIO，2.5D 图在 `a3d_e_node` 进程里，
> 没有"只清格子"的接口，所以「清空地图」= **复位**（重启 `a3d_e_node` +
> `a3d_odom`，ENU 原点/朝向基准全部重来、旧目标作废）。台架实测 0.97 s 返回、
> 约 5 s 后 `A3D-E enabled` 重新出现、12 s 门控窗口后才好给新目标。
> 细节与踩过的坑（`cannot use Destroyable because destruction was requested`）
> 见《A3DE启动与PC连接手册》§5.3。

---

## 五、PC 连不上 / 连上没数据 —— 排查顺序（实机验证过的根因）

先跑自检（**不需要雷达、不动车、几乎不加热**，约 40 秒）：
```bash
./tools/link_selftest.sh
```
- `PASS` → 桥接程序和 PC 端都没问题，**剩下的问题在「网络」或「雷达数据源」**
- `FAIL1` → ROS 内部收不到点云（看下面根因 A）
- `FAIL2` → 桥接收到了但解析失败（看根因 B）
- `FAIL3` → 端口/程序问题

> 关键认知：**「已连接」≠「有数据」**。桥接现在会主动连接并每秒发一次心跳，
> 所以 PC 页面「已连接但点云是空的」= 数据源问题，不是网络问题。
> 板端日志看 `已发 N 帧` 和 `源帧=` 两个数字即可区分。

### 根因 A：`ROS_LOCALHOST_ONLY` 没开 → 板子上谁都收不到 `/livox/lidar`（最坑）
症状：节点都起来了、日志一切正常，但
`ros2 topic echo /livox/lidar` 什么都收不到；A3D 不打印 `state=` 行；
桥接日志一直 `已发 0 帧`。
原因：`eth0=192.168.1.5/32`（接雷达）与 `wlan0=192.168.1.x/24`（连路由器）**同一网段**，
再叠加雷达 3 MB/s 的 UDP 流，Fast DDS 挑错了 locator，消息被静默丢弃
（`ros2 topic list` 能看到话题和发布者，就是收不到数据）。
修复：`env_ros.sh` 已**强制** `export ROS_LOCALHOST_ONLY=1`。
验证：
```bash
source ~/work_space_A3DE/env_ros.sh && echo $ROS_LOCALHOST_ONLY   # 必须是 1
ros2 topic echo /livox/lidar --once --field width                 # 应打印 20064 左右
```
⚠ 改过环境后要 `ros2 daemon stop`，否则 CLI 的 daemon 还带着老环境，会误报「话题没有发布」。

### 根因 B：解析 livox 点云失败
症状：`点云解析失败: All fields need to have the same datatype`
原因：livox 的 PointCloud2 里 x/y/z 是 `float32`，`timestamp` 是 `float64`，
`sensor_msgs_py.read_points_numpy` 要求所有字段同类型，直接抛异常。
修复：桥接改成按字段 offset 取 strided view（`cloud_to_xyz`），A3D 本来就是这么做的。

### 根因 C：`--mode cloud` 依赖 FAST-LIO，但 `run_a3d.sh` 不启 FAST-LIO
症状：`已发 0 帧`，PC 页面全空。
修复：默认改成 `--mode auto`：有 `/cloud_registered` 就用它，否则退回 `/livox/lidar`。
顺手记牢：本机雷达 `xfer_format=0`，`/livox/lidar` 发的是 **PointCloud2**，
所以 `--mode raw`（订阅 CustomMsg）在这台机器上**永远 0 帧**。

### 根因 D：网络压根不通（PC 地址不对）
板子连 `fuzhe-5G` 时地址是 `192.168.1.110`，此时**没有 10.42.0.x 网段**，
而脚本默认推 `10.42.0.149` → 必然连不上。二选一：
```bash
# ① 板子开热点（板子 10.42.0.1，会断开 fuzhe-5G，SSH 会断）
sudo ./start_hotspot.sh
# ② PC 也连同一个路由器 fuzhe-5G，用 PC 的实际 IP
ipconfig                                  # 在 PC 上查
./run_a3d.sh --pc 192.168.1.<PC的实际IP>
```
在板子上确认：
```bash
ip route get <PC的IP>                     # 出口网卡和源地址对不对
ping -c2 <PC的IP>
./run_a3d.sh ...                          # 第 7a 步会自动探测 8099/9099
```

### 「连上就立刻断开」怎么定位
PC 端日志现在会写断开原因，例如：
```
[data] 开发板断开（对端关闭了连接（板子上的桥接退出了？Ctrl-C / 掉电 / 重启））
```
- 若是「对端关闭」→ 板子上的进程退出了：**过热重启**是最常见原因
  （见开头散热警告，`journalctl -k | grep -i thermal`，`last -x reboot` 看重启记录）
- 若是「连接异常 …reset」→ WiFi/热点本身掉了，先看 `nmcli device` 状态
- Windows 侧：防火墙要把 8099/9099 放行，且当前网络配置文件要设为「专用网络」

## 六、当前已知待办
1. ~~`lower_bridge` 未接停机闩锁~~ —— **已修复**：`tick()` 里每 200 ms 检查 `.estop`，
   闩锁存在就只发 `S`；PC 页面「停止」按钮已复用它（点「启动」可清除闩锁）
2. ~~稳定域/门控是旧参数~~ —— **已修**：`a3d_params.yaml` 改成 `/**` 键 +
   非对称 20/12/10 + flatness 0.92 + distance 保留窗口；启动日志会打印实际值
3. ~~没目标时车自己跑~~ —— **已修**：`require_goal: true` + `WAIT_GOAL` 状态
4. ~~angle 模式 `/odom.twist` 恒 0~~ —— **已修**：`a3d_odom` 主速度源是
   `/a3d/motion_setpoint`
5. ~~GNSS 硬拉回导致画龙~~ —— **已修（A 方案）**：门控 + 跳变拒绝 + 加权限幅 +
   坐标系对齐，见「四·七」。**未做**：EKF / LIO 融合（见交接手册 B/C）
6. ~~搬运后无法清图~~ —— **已加**：PC 页面「清空地图」+ `/a3d/clear_map`
7. **A3D-E 脱困（D1–D4 / ESCAPE）仍未合入**：pocket 类死路没有脱困手段，
   要合请按《integration项目关键待修改交接书》第 5 节做文件级移植
8. **地面按环采样导致 cell 稀疏**（室外实测 valid_cells 28–46/120）：根因是
   195 mm 安装高 + 1.9° 垂直间隔 + 1 m cell。加大 cell（2.0 m）实测更差；
   待办是在 `local_map.extract()` 之后做径向插值补洞，或用融合地图多帧填缝。
   当前用「失效自愈转一圈」弥补
9. 20 Hz 余量偏紧：RK3588 上合成点云实测单帧约 **66 ms**（x86 是 28.9 ms），
   20 Hz 的预算只有 50 ms。温度走高或出现 `proc=` 明显上涨时，把
   `control_rate_hz` 降到 15（不要降 `r_max`，会改变算法语义）
9. 电池信息未显示（STM32 ASCII `STATUS` 无电池字段）
10. 架空时 A3D 长期 `STALLED` 属正常现象，实地测试才准
