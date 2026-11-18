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
2. 3D 点云（拖拽旋转/滚轮缩放/保存 PCD）
3. Nav2 俯视图（若跑 Nav2 时才有）
4. **A3D 24 相位势场**（极坐标：红=阻挡/黄=可通行/绿=畅通）+ theta/vR/dist
5. **A3DE 状态机**（state 大字 + 原始串）
6. **GNSS 搜星与连接**（定位解/卫星数/HDOP/经纬度）
7. **GNSS 导航图**（轨迹折线 + 机器人 + 目标点；填经纬度 → 前往目标）

## 三、下发 GNSS 目标点
页面上「GNSS 导航图」栏填入**目标纬度 / 目标经度** → 点「➤ 前往目标」
→ PC 换算成相对原点（首个定位点）的米 → 板子 `/goto` → `ros2 topic pub /goal_pose` → A3D 导航

## 四、紧急停机
页面红色大按钮 → PC → 板子 `/estop` → 写串口 `S` + 触碰 `~/work_space_A3DE/.estop` 闩锁
→ `lower_bridge` 若接入也需读该闩锁（⚠️ 待办：`lower_bridge` 目前还没加闩锁检查）

## 五、当前已知待办
1. **`lower_bridge` 未接停机闩锁** —— 按了紧急停机后 A3D 的 `/cmd_vel` 可能又把车开起来
2. 电池信息未显示（STM32 ASCII `STATUS` 无电池字段）
3. 架空时 A3D 长期 `STALLED` 属正常现象，实地测试才准
