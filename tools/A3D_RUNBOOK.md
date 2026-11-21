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
ros2 run a3d_nav a3d_node --ros-args \
  -p cloud_topic:=/livox/lidar -p odom_topic:=/odom -p startup_spin:=false
```

**判断是否正常**（看 ⑥ 的日志，不用 topic 探测）：
```
state=NAVIGATE best=3 theta=+45.0deg vR=0.68 map=4561 icp=0.14   ← 正常
state=STALLED  best=-1 (且一直不变化)                              ← 无可行方向
```
- `STALLED` 初始几秒正常；长时间 `best=-1` 说明周围被判定为不可通行或底盘没动
- 架空时轮子空转、里程计不动，A3D 会反复 `STALLED`，**属正常**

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
2. 电池信息未显示（STM32 ASCII `STATUS` 无电池字段）
3. 架空时 A3D 长期 `STALLED` 属正常现象，实地测试才准
