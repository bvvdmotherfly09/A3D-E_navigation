# A3DE 启动与 PC 连接手册

> 适用：板端跑 **Host_Computer 最新整套**（FAST-LIO2 iEKF + A3D-E + lower_bridge），
> PC 侧继续用原来的 `web_ui` 页面 / `a3d_pc_win.py` 监视器。
> 机器：LubanCat-4 / RK3588，Ubuntu 22.04，ROS 2 Humble
> 基线：`integration-final` @ `ced328f`（含 `src/a3d_board_io`、`tools/run_a3de.sh`）
> 本文所有"实测"数字都是 2026-12-06 在**架空在测试台**的实车上跑出来的。

---

## 0. 一页速查

```
上电 → 等系统起来（约 40 s）→ 车放平、别碰它
  ① cd ~/work_space_A3DE && ./run_a3de.sh --check      # 预检
  ② rm -f .estop                                        # 或 PC 点「启动」
  ③ ./run_a3de.sh --pc <PC的IP>                         # 起整套
  ④ 看四个 ✔：LIO 初始化 / 初始化质量 / A3D-E 就绪 / 底盘桥就绪
  ⑤ PC 上跑 a3d_pc_win.py → 浏览器 http://127.0.0.1:8099/
  ⑥ 页面上填目标经纬度 → 点「➤ 前往目标」
  ⑦ 结束：Ctrl-C（或 ./run_a3de.sh --stop），确认 0 残留
```

**红线**：上电后、点「前往目标」之前，**车必须完全静止**（LIO 的初始化门限是
`|ω|<0.05 rad/s`）。车在动的时候初始化，位姿会直接跑飞（实测到过 1.4e4 m）。

---

## 1. 首次部署（只做一次）

### 1.1 编译 host_stack

```bash
cd ~/work_space_A3DE
REPO=~/work_space_A3DE/A3D-E_navigation

mkdir -p host_stack/src
# ① Host_Computer 的算法包
git -C $REPO archive origin/Host_Computer src/a3d_nav src/fast_lio src/a3de_deploy \
  | tar -x -C host_stack/src --strip-components=1
# ② 板上的点云桥（PC 推点云要用，Host 分支没有）
cp -r ws_lio/src/a3d_bringup host_stack/src/
# ③ 本仓库的 glue 包（话题适配 + 安全门控）
cp -r $REPO/src/a3d_board_io host_stack/src/

# ④ 打三处上板补丁（幂等，可重复跑）
$REPO/tools/apply_host_patches.sh host_stack --deskew

# ⑤ 编译 —— 实测 152 s
cd host_stack
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

⚠ **不要**对 `~/work_space_A3DE` 整棵树 `colcon build`：`ws_lio` 和 `a3de_host` 里有同名包
（`a3d_nav`、`fast_lio`、`a3d_bringup`），会直接报 duplicate。

三处补丁各为什么（`apply_host_patches.sh` 有注释）：

| # | 文件 | 改动 | 不打的后果 |
|---|---|---|---|
| 1 | `fast_lio/CMakeLists.txt` | `${<pkg>_TARGETS}` → `ament_target_dependencies` | **Humble 编不过**：`pcl_conversions.h: No such file` |
| 2 | `a3d_nav/a3d_node.py` | GNSS 新鲜度 `0.5 s` → `gnss_hold` 参数 | GNSS 固定 1 Hz 下，目标方位校正每半秒"生效/失效"来回跳 |
| 3 | `fast_lio/preprocess.cpp` | 读 `timestamp` 算 `curvature` | 不做去畸变；转向时一帧 4.6°，6 m 处等效 24 cm 误差 |

### 1.2 拷启动脚本到工作区根

```bash
cp $REPO/tools/{env_a3de.sh,run_a3de.sh} ~/work_space_A3DE/
chmod +x ~/work_space_A3DE/{env_a3de.sh,run_a3de.sh}
```

`env_a3de.sh` 刻意**不 source** `ws_lio` / `a3de_host`（避免同名包互相遮蔽），
只 source：`/opt/ros/humble` → `ws_livox_ros2` → `host_stack`。

### 1.3 目录速查

| 路径 | 是什么 |
|---|---|
| `~/work_space_A3DE/host_stack/` | A3DE 新链路工作区（`--symlink-install`，改源码即生效） |
| `~/work_space_A3DE/a3de_host/` | 老链路（integration-final）安装树，**回退用，别删** |
| `~/work_space_A3DE/.a3d_run/` | 两套链路共用的日志目录 |
| `~/work_space_A3DE/bags/` | ROSBAG 录制 |
| `~/work_space_A3DE/.estop` | 停机闩锁（存在 = 车不会动） |

---

## 2. 每次上电启动

### 2.1 预检（30 秒）

```bash
cd ~/work_space_A3DE
./run_a3de.sh --check
```

期望输出（实测）：

```
== 0. 预检 ==
   SoC=38°C
   ✔ eth0=192.168.1.5
   ✔ 雷达 192.168.1.176 可达
   ✔ 下位机 /dev/ttyACM0
   ✔ GNSS /dev/ttyUSB0
   ! 停机闩锁存在 → 车不会动（PC 点「启动」或 rm -f .estop）
   ✔ a3d_nav → /home/cat/work_space_A3DE/host_stack/install/a3d_nav
   ✔ fast_lio → …/host_stack/install/fast_lio
   ✔ a3d_board_io → …/host_stack/install/a3d_board_io
```

- 雷达那行 **ICMP 丢包是常态**（实测 3 发 1 收仍能正常出点云），不用管；
  点云通不通看第 1 步。
- 最后三行是"同名包遮蔽"检查：必须都指向 `host_stack`。若指向 `ws_lio`/`a3de_host`，
  说明当前 shell 里 source 过老环境 —— 新开一个终端再跑。

### 2.2 解除停车闩锁

```bash
rm -f .estop          # 或者 PC 页面点绿色「▶ 启动」
```

### 2.3 起整套

```bash
./run_a3de.sh --pc 10.42.0.149      # 换成你 PC 的 IP；不加 --pc 就不推 PC
```

启动顺序（脚本自动做，约 **45–50 秒**）：

```
0 预检 → 1 雷达驱动 → 2 GNSS → 3 IMU 单位中继(g→m/s²) → 4 FAST-LIO2
        → 5 静态 TF(lio_body→base_link) → 6 A3D-E → 7 PC 遥测适配层
        → 8 底盘桥 → 9 推 PC（web_ui + 点云桥）
```

**每一步都要看到 ✔**（实测输出，架空静止时）：

| 步 | 期望 | 不看会怎样 |
|---|---|---|
| 1 雷达 | `✔ /livox/lidar = PointCloud2` | 红字 → 网线/供电；`ping -I eth0` |
| 2 GNSS | `✔ /gnss/fix + /gnss/status` | `--no-gnss` 可跳过，但目标方位校正失效 |
| 3 IMU 中继 | `✔ 中继已起：/livox/imu → /livox/imu_si` | 不打 → LIO 永不初始化 |
| 4 LIO | `✔ LIO 已初始化` + `✔ 初始化质量 \|g\|=9.81 m/s²` + `✔ 重力倾角=5.2°` | 见 §7 F2 |
| 5 静态 TF | `✔ z=-0.195 pitch=-0.0872665` | 坡度判据会偏 |
| 6 A3D-E | `✔ A3D-E 已就绪` | 红字 → 看 `.a3d_run/a3d.log` |
| 7 适配层 | `✔ 适配层已起（require_goal=true）` | PC 页面全空 |
| 8 底盘桥 | `✔ 底盘桥就绪（自转已禁用）` | 车不动 |
| 9 推 PC | `✔ 点云通道已连 PC:9099` | PC 上看不到点云（状态页仍可看） |

**重力倾角 5.2°** 就是雷达的前倾安装角（实测值）；它被 §5 的静态 TF 补偿掉了，
所以 `map→base_link` 应该是水平的（实测 pitch/roll = **0.23°/0.23°**）：

```bash
source env_a3de.sh
ros2 run tf2_ros tf2_echo map base_link      # RPY 应 <1°
```

> 如果这里读到 ≈±5°，说明 TF 符号填反了：把 `A3D_MOUNT_PITCH` 取反。

### 2.4 启动后 30 秒自检（三个命令）

```bash
source env_a3de.sh

# ① 频率：odometry 10 Hz、IMU 200 Hz、lidar 10 Hz
ros2 topic hz /lio/odometry        # ≈10
ros2 topic hz /livox/imu_si        # ≈200

# ② 状态：gate 应该是 no_goal（还没给目标），车不会动
python3 - <<'EOF'
import json, rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('peek')
n.create_subscription(String, '/a3d/status',
                      lambda m: (print(json.dumps(
                          {k: json.loads(m.data).get(k) for k in
                           ('state','x','y','yaw','dist','valid_cells','map_points',
                            'goal','goal_received','lio_ok','gate','fr1_hz','pred_err_m')},
                          ensure_ascii=False, indent=1)), rclpy.shutdown()), 10)
rclpy.spin(n)
EOF

# ③ 门控日志（没目标时应看到这条）
grep 门控 .a3d_run/telemetry.log | tail -2
#  → 门控生效（no_goal）→ 发零速
```

实测输出：

```json
{ "state": "ARRIVED", "x": 0.01, "y": 0.007, "yaw": -0.001, "dist": 0.01,
  "valid_cells": 10, "map_points": 5513, "goal": null, "goal_received": false,
  "lio_ok": true, "gate": "no_goal", "fr1_hz": 10.26, "pred_err_m": 0.001 }
```

`state=ARRIVED` 且 `dist≈0` 是**正常的**：目标默认就是原点（= 上电位姿），
它的作用是"没收到 PC 目标之前，车只想原地待着"，而真正禁止起步的是 `gate=no_goal`。

---

## 3. 架空（测试台）验证流程

车架空时轮子会空转，适合在不挪车的情况下验证整条链路。实测 5 分钟跑完：

```bash
# ① 解除闩锁后起整套（不推 PC）
rm -f .estop && ./run_a3de.sh --no-pc

# ② 走 HTTP 接口下发目标（等价于 PC 页面点「前往目标」）
curl -s -X POST "http://127.0.0.1:8080/goto?x=1.5&y=0"
#  → {"ok": true, "confirmed": true, "msg": "已下发目标 (1.50, 0.00) m，A3D 已确认收到"}

# ③ 看底盘到底有没有收到指令（另一个终端，直接读串口）
python3 - <<'EOF'
import serial, time
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1); t0 = time.time()
while time.time() - t0 < 3:
    l = s.readline().decode(errors='replace').strip()
    if l: print(l)
EOF
#  → OK V 0.286 -0.286      （原地左转：A3D 先对准目标）
#  → OK V -0.286 0.286

# ④ 急停
curl -s -X POST http://127.0.0.1:8080/estop
#  → {"ok": true, "sent": true, ...}；串口立刻 OK STOP；
#    .a3d_run/telemetry.log 出现「检测到停机闩锁 → 只发零速」

# ⑤ 清图（LIO 模式下应如实拒绝）
curl -s -X POST http://127.0.0.1:8080/map/clear
#  → {"ok": false, "reason": "lio_no_grid",
#     "msg": "LIO 模式没有可清的栅格：地图在 fast_lio 的 ikd-Tree 里。搬运后请重启 fast_lio…"}

# ⑥ 录一段 bag（可选）
curl -s -X POST "http://127.0.0.1:8080/record?action=start"
sleep 5
curl -s -X POST "http://127.0.0.1:8080/record?action=stop"
#  → 16 个话题，5 s ≈ 19 MB
```

**架空时的正常现象**（别当成故障）：

- 车不走，A3D 会 `LOW_FORCE` / `ARRIVED` / `best=-1` 反复跳；`valid_cells` 只有 5–10/144
  （测试台上雷达看到的是房间地面和桌腿，不是平整可通行地面）。
- 触发了自愈/D1–D4 也正常：它以为被卡住了。
- **不要**在架空状态下判断"算法好不好用"，那必须实地。

---

## 4. 连接 PC

### 4.1 PC 侧准备（Windows）

1. 把 `a3d_pc_win.py` 拷到 PC，装 Python 3（`pip install websockets msgpack numpy` 之类，
   按脚本头部注释）。
2. 运行：

```bat
python a3d_pc_win.py
```

它会在 PC 上起两个端口：

| 端口 | 方向 | 内容 |
|---|---|---|
| **8099** | 板 → PC（HTTP POST `/push`）+ PC 浏览器 | 状态 JSON 每秒一次；浏览器看 `http://127.0.0.1:8099/` |
| **9099** | 板 → PC（TCP） | 点云 + 24 相位面板 JSON |

3. **Windows 防火墙放行 8099 / 9099**（入站）。这是最常见的"连不上"原因。

### 4.2 板端连 PC

```bash
./run_a3de.sh --pc 10.42.0.149        # 你的 PC 的 IP
```

脚本会**先自检连通性**再启动推流，两种网络都行：

| 场景 | 板子 IP | PC 该连的 SSID / 网段 | 启动命令 |
|---|---|---|---|
| 都连路由器 | `wlan0` 192.168.1.x | 同一个路由器 | `./run_a3de.sh --pc <PC-IP>` |
| 板子开热点 | `10.42.0.1` | SSID `A3D-ROBOT` / `a3d12345` | `sudo ./start_hotspot.sh` 后同上 |

> 热点会**断开当前 WiFi**，SSH 会掉，之后用 `ssh cat@10.42.0.1` 重连。

### 4.3 三种连法（从简到全）

| 想要什么 | 怎么做 |
|---|---|
| 只看状态/下发目标（不要点云） | 板端 `./run_a3de.sh --no-pc`，PC 浏览器直接开 `http://<板子IP>:8080/` |
| 状态 + 点云（推荐） | 板端 `./run_a3de.sh --pc <PC-IP>`，PC 跑 `a3d_pc_win.py` |
| 只验证链路是否通 | 板端 `./run_a3de.sh --pc <PC-IP>`，看板端日志第 9 步的两个 ✔ |

### 4.4 连不上的排查顺序（按命中率排）

```bash
# ① 板端到底推没推？（板端）
grep -E "\[push\]" .a3d_run/webui.log | tail -3
#   ✔ 正常："每秒推送到 http://<PC>:8099/push" + "本机在到 PC(...) 的链路上是 x.x.x.x"
#   ✘ 若出现"推送失败第 N 次"，后面会跟 errno 提示 → 对号入座看 ②③

# ② 端口通不通（板端，直接打 PC）
for p in 8099 9099; do timeout 4 bash -c "</dev/tcp/<PC-IP>/$p" 2>/dev/null \
  && echo "$p 通" || echo "$p 不通"; done

# ③ 点云桥连上没（板端）
grep -E "已连接|数据源|已发" .a3d_run/bridge.log | tail -3
#   ✔ "已连接 PC x.x.x.x:9099（数据源=points）" + "已发 N 帧 / M MB，丢 0"
```

| 现象 | 原因 | 处理 |
|---|---|---|
| `8099/9099 不通` + `ECONNREFUSED` | PC 程序没跑 / 端口不对 | 先起 `a3d_pc_win.py` |
| `8099/9099 不通` + `ETIMEDOUT` | 网段不同 或 Windows 防火墙 | 同一路由器；放行入站 8099/9099 |
| 连上了但 `0 帧` | 数据源问题，不是网络 | `ros2 topic hz /livox/lidar`；确认 source 了 `env_a3de.sh` |
| 点云有但一直断 | 带宽/CPU 不够 | 板端加 `--rate-div 2`（桥接降采样） |
| 页面全空但端口通 | 板端适配层没起 | `grep 适配层 .a3d_run/telemetry.log` |

### 4.5 PC 页面看到的都是什么

页面上的数据来自两个源，**都能在板端对应到具体话题**：

| 页面元素 | 板端来源 |
|---|---|
| 24 相位势场柱状图 | `/a3d/sectors`（**27 个 float**：24 个扇区 + theta + v_ratio + dist） |
| 目标回显「A3D 已确认收到」 | `/a3d/status` 的 `goal` 字段（适配层回显） |
| 位姿 x/y | `/a3d/status` 的 `x/y`（来自 `/lio/odometry`） |
| GNSS 经纬度/搜星 | `/gnss/fix`、`/gnss/status` |
| 定位健康度 | `/odom/status`（JSON，含 `gnss.state` / `gate` / `lio.ok`） |
| 点云 | `/livox/lidar` → TCP 9099 |
| 急停/启停 | `.estop` 文件闩锁 |

---

## 5. 操作流程

> **⚠️ 启动朝向协议（新增，必须遵守）**：**每次启动时把车头对准正北**。
> a3d_odom 的航向只来自陀螺积分、零点在开机那一刻（Mid-360 没有磁力计/姿态），
> 所以"车头朝北"就是唯一能把惯性系一次性摆正的约定 —— 节点据此取
> `initial_psi = +90°`，开机瞬间的 ENU 就基本是真的东北，PC 用经纬度换算的
> 米制目标立刻就是对的。
>
> 摆好之后**先直行 3–5 m**，等日志出现
> `自动标定 odom→ENU 帧旋转 psi=…（相对启动协议偏 ±X°）`，
> 这时 ENU/里程计/目标三者才算对齐（已下发的目标会被**自动重新配准**，
> 世界位置不变）。详见《V3上实车GAP与部署方案》§15。

### 5.1 下发目标（PC）

两种方式，走同一条链路：

* **点选**：点「🎯 手动指定导航点」→ 在「GNSS 导航图」上点一下（按钮高亮、
  光标变十字；`Esc` 取消）→ 立刻按那一点的经纬度下发；
* **填经纬度**：填**目标纬度 / 经度** → 点「➤ 前往目标」。

> 导航图是**北朝上**的，机器人画成蓝色箭头（指哪是车头）。箭头下面一行写着
> `朝向 · 航迹角 · 帧旋转差`：板端 `initial_psi`（上电时车头朝哪）没标定时，
> 那个差能到 ±180°，PC 会自动补偿到显示上并给出提示 —— 只影响显示，不改板端。
PC 会换算成本次上电位姿为原点的米，POST `/goto?x=&y=` → 板端发布 `/goal_pose`。

- 成功提示：`✔ 已下发目标 (x, y) m，A3D 已确认收到`
- 若提示"没收到 A3D 回显"：`grep 'new goal' .a3d_run/a3d.log` 一条都没有 → 适配层没起。

**目标坐标系**：上电那一刻的位姿为原点。搬车/换场地后**必须重启整套**
（LIO 没有全局重定位，"原点"会变）。

### 5.2 急停 / 启停（PC）

| 按钮 | 板端动作 | 恢复 |
|---|---|---|
| 红色「紧急停机」 | 写 `.estop` + 尝试发 `S` | 点绿色「启动」（删 `.estop`） |
| 橙色「■ 停止」 | 写 `.estop` | 同上 |

安全设计：适配层是 `/a3d/motion_setpoint` 的**唯一发布者**，`.estop` 存在就只发零速；
底盘桥每 200 ms 查一次闩锁。**两道都生效**（1 Hz 实测：点急停后串口立刻 `OK STOP`）。

### 5.3 搬运 / 挪车之后：点「清空地图」= **复位**

V3 的 2.5D 图在 `a3d_e_node` 进程里（`SourceV15` 的 `LocalMap`），**没有"清掉一部分"
的接口**；而且搬运之后旧图和旧目标全都没有意义了。所以板上把这个按钮做成了**复位**：

> **PC「清空地图」= 重启 `a3d_e_node` + `a3d_odom`，以当前位姿为新原点，
> 并作废旧目标（必须重新下发）。**

实测响应（`POST /map/clear`，2026-12-10 台架 0.97 s）：

```json
{ "ok": true, "reason": "", "via": "client", "action": "a3de_restart",
  "killed": ["a3d_nav/lib/a3d_nav/a3d_e_nod[e]:ok",
             "a3d_nav/lib/a3d_nav/a3d_odo[m]:ok"],
  "hit": 2,
  "msg": "已复位：重启请求已命中 2/2 个目标（A3D-E + 里程计）…" }
```

**板端不再谎报**：一条 `pkill` 都没命中时返回
`{"ok": false, "reason": "no_match", ...}`（HTTP 503），并提示去
`telemetry.log` 看原因（通常是节点用别的路径启动、或已经挂了）。

> **搬车之后朝向还是准的吗？** 只要没断电，陀螺一直在积分（平移不影响，
> 只有转动被积分），**朝向是准的**；废掉的是位置（odom 不知道车被搬过）。
> 而「清空地图」= 复位重启，会把朝向基准一起重置 —— 所以复位后按
> 「🎯 手动指定导航点」重新给目标即可，PC 那边轨迹、旧目标、朝向补偿会同时清零。

操作顺序（**户外够不到板子也能全程从 PC 完成**）：

```
1. 把车摆到新位置、停稳（复位后 ENU 重新等 GNSS 窗口，约 3–13 s）
2. PC 点「清空地图」               → 返回上面那段 msg（0.5–2 s）
3. 等 12 s，页面「状态」回到 gate=no_goal
4. 填新的目标经纬度 → 点「➤ 前往目标」
```

为什么连 `a3d_e_node` 一起重启：它的 ESCAPE 状态机里存着**旧坐标系下的虚拟目标点**，
只清图不重启的话车会朝那个已经不存在的点冲过去。

**自动兜底（同样不需要碰板子）**：位姿曾经正常过、之后断流超过 **15 s**，
遥测层会自动做一次同样的复位（日志 `复位（定位断流 15s（自动 #1））`），
最多连续 5 次。进程冻死（`SIGSTOP`/死锁）时 SIGTERM 无效，会自动补 `SIGKILL`
（日志里 `…:KILL`）。

#### ⚠ 2026-12-10 实机踩过的坑：按钮报 `cannot use Destroyable…`

现场症状：**其他功能都正常**（页面、急停、启停、录制），只有「清空地图」失败，
`/goto` 也失败，返回

```
{"ok": false, "reason": "exception",
 "error": "cannot use Destroyable because destruction was requested"}
```

根因是两件事叠在一起：

1. **`rclpy` 默认接管 SIGTERM**（`SignalHandlerOptions.ALL`）。`pkill web_ui.py`
   只把 ROS 上下文 shutdown 掉、**进程不退** —— HTTP 还活着（所以页面看着正常），
   但进程内的 client/publisher 全废（就是上面那句），`lidar_watch` 的 finally
   还顺手 `destroy_node()`。
2. 这个僵尸页面**占着 8080**，下一轮 `run_a3de.sh` 起的 web_ui 绑不上端口直接退出
   （`OSError: Address already in use`），PC 连的还是那个死页面。

已修（`tools/web_ui.py` + `tools/run_a3de.sh`）：

* `rclpy.init(signal_handler_options=NO)` + 自己装 SIGTERM/SIGINT → 收到就干净退出；
* 节点万一死了（`/diag` 里 `ros.alive=false`），`clear_map` / `publish_goal`
  自动改走**独立进程** `tools/a3d_ros_cli.py`（2–4 s，不依赖本进程上下文）；
* 启动时端口被占 → 明确报错退出（退出码 3）；`run_a3de.sh` 用 `--force` 抢占，
  `--stop` 里对 web_ui 补 `SIGKILL`；
* `GET /diag` 一眼看健康度：`ros.alive` / `clear_map.client` / `fallback_cli`。

现场自救（老版本残留时）：`kill -9 <占用8080的PID>`，或
`python3 web_ui.py --force`。查是谁占着：

```bash
ss -ltnp | grep ':8080 '
curl -s http://127.0.0.1:8080/diag        # ros.alive 必须是 true
```

### 5.4 录 bag

页面「录制 / 停止录制」按钮，或 §3 的 curl。
录进 16 个话题：`/livox/lidar`、`/livox/imu`、`/lio/*`（经 `/odom`、`/a3d/ssmap` 转出）、
`/a3d/status`、`/a3d/sectors`、`/a3d/motion_setpoint`、`/gnss/*`、`/tf`…

---

## 6. 状态判读

### 6.1 五个日志各看什么

| 文件 | 正常 | 异常信号 |
|---|---|---|
| `.a3d_run/lio.log` | `IMU Initial Done` + `Initialize the map kdtree` | 反复 `No point, skip this scan!` = **没初始化**（车在动/IMU 中继没起） |
| `.a3d_run/a3d.log` | `state=NAVIGATE … proc=50~65ms` | `state=FAILED`；`cells=` 长期个位数 |
| `.a3d_run/telemetry.log` | `门控生效（no_goal）` 直到给目标 | `gate=lio_far` / `LIO 位姿单帧跳变` = EKF 有问题 |
| `.a3d_run/lower.log` | `lower ready: READY` | `lower reply: ERR` 连发 |
| `.a3d_run/webui.log` | `[push] 每秒推送` | `推送失败第 N 次` |

### 6.2 `/a3d/status` 关键字段

| 字段 | 含义 | 正常值（架空/实地） |
|---|---|---|
| `gate` | 安全门控 | `no_goal`（没给目标）/ 空（已放行）/ `estop` / `lio_timeout` / `lio_far` |
| `lio_ok` | LIO 是否在发 | `true` |
| `fr1_hz` | LIO 锚点频率 | 9–10.5 |
| `pred_err_m` | 锚点间航位推算误差 | < 0.05（实测 0.001） |
| `pose_jump_m` | 单帧最大位姿跳变 | 0（>2 会打 WARNING） |
| `valid_cells` | 可用格子数 | 架空 5–10；平地实地应 ≥40 |
| `state` | 状态机 | `NAVIGATE`（在走）/ `ARRIVED` |
| `resetting` | 是否正在复位 | `false`；复位后 12 s 内为 `true`（期间只发零速）|
| `reset_count` | 本次上电复位次数 | 0（正常）/ 1+（点过「清空地图」或自动兜底过）|

### 6.3 性能基线（本机实测）

| 指标 | 实测 |
|---|---|
| `/livox/lidar` | 9.95 Hz，**20 064 点/帧** |
| `/livox/imu_si` | 200.0 Hz |
| `/lio/odometry` | **10.05 Hz** |
| `/lio/local_map` | **1.8 Hz**（名义 5 Hz；重建/裁剪时有 2 s 级长间隔 → 故 `map_timeout: 3.0`）|
| `/a3d/status` `/odom` `/a3d/motion_setpoint` | 10 Hz |
| A3D 规划耗时 `proc_ms` | **p50 58 ms，p95 65 ms，max 96 ms** |
| `map_points` | 5 500–9 000 |
| SoC 温度 | 空载 35–39 °C；跑整套 39–44 °C |

> ⚠ `proc_ms` 已经贴住 16 Hz（62.5 ms）的预算。若持续 > 60 ms，把
> `control_rate_hz` 从 16 降到 12（改 `a3d_board_io/config/a3d_robot_overlay.yaml`）。

---

## 7. 停止、回退、故障速查

### 7.1 停止

```bash
./run_a3de.sh --stop      # 或在前台脚本里 Ctrl-C
```

**必须确认 0 残留**（本机实测踩过：`ros2 run` 只是壳，kill 壳带不走真节点，
节点进程名是 `python3`，`pkill -x a3d_e_node` 匹配不到）：

```bash
ps -eo args --no-headers | grep -cE "host_stack/instal[l]/"    # 应为 0
```

（`run_a3de.sh` 的 `stop_all` 已修：按安装路径匹配 + 排除自身/父进程 + 失败时 `-9` 兜底。）

### 7.2 回退到老链路（A3D + a3d_odom + 2.5D 栅格）

```bash
./run_a3de.sh --stop
./run_a3d.sh --pc <PC-IP>
```

两套**不能同时跑**（抢串口，且都会发 `/a3d/motion_setpoint`）。老链路文件一行未改。

### 7.3 故障速查

| # | 现象 | 原因 | 处理 |
|---|---|---|---|
| F1 | 第 1 步 `✘ 雷达未就绪` | 网线/供电；或没 source env | `ping -I eth0 192.168.1.176`；重开终端 |
| F2 | 第 4 步 `✘ 初始化失败` / `lio.log` 刷 `No point` | **车在动**；或 IMU 中继没起 | 让车静止 → `--stop` → 重跑；确认第 3 步 ✔ |
| F3 | LIO 起来了但 `gate=lio_timeout` | `/lio/odometry` 断流 >1 s | 看 `lio.log` 是否在报错；雷达是否掉线 |
| F4 | `gate=lio_far` | 位姿跑飞（初始化时车在动） | 重启 LIO，静止重来 |
| F5 | 给了目标车不动，`best=-1` | 附近没有可通行方向 | 看 `valid_cells`；架空时属正常 |
| F6 | 车动但 PC 页面不动 | 适配层/推送问题 | `grep 门控 .a3d_run/telemetry.log`；`grep \[push\]` |
| F7 | 点了「清空地图」没反应 / 报 `reset_disabled` | 适配层还是旧版本（`map_reset_mode=none`）| 确认 `ros2 param get /a3d_pc_telemetry map_reset_mode` = `restart` |
| F7b | 点「清空地图」/「前往目标」报 `cannot use Destroyable because destruction was requested` | **web_ui 的 ROS 节点已经死了**（旧版 rclpy 吞掉了 SIGTERM，进程没退但上下文没了）；同时它还占着 8080，新一轮 web_ui 起不来 | `curl -s localhost:8080/diag` 看 `ros.alive`；`kill -9 $(ss -ltnp \| grep ':8080 ' \| grep -o 'pid=[0-9]*' \| cut -d= -f2)` 后重跑 `./run_a3de.sh`（新版已自愈：CLI 兜底 + `--force`）|
| F7c | 点「清空地图」报 `no_match` | `pkill` 一条都没命中：`a3d_e_node`/`a3d_odom` 是用别的路径起的 | `pgrep -af a3d_e_node` 看实际路径；`grep 复位 .a3d_run/telemetry.log` |
| F10 | 复位后车不动 | 旧目标已作废，必须重新下发 | 重新点「前往目标」；看 `gate` 是否 `no_goal` |
| F11 | 复位后 LIO 一直不回来 | 车在动 → LIO 初始化不了 | 车停稳；`grep watchdog .a3d_run/lio.log` 看是否在循环重启 |
| F8 | 温度 > 80 °C 掉频 | 长期满载 | 停 10 min；确认风扇（`echo 255 > /sys/class/hwmon/hwmon8/pwm1`） |
| F9 | 编译报 `duplicate package` | 在 `~/work_space_A3DE` 整树 build | 只在 `host_stack/` 里 build |

---

## 8. 附录

### 8.1 话题 / 服务

| 名字 | 类型 | 谁发 | 用途 |
|---|---|---|---|
| `/livox/lidar` `/livox/imu` | PointCloud2 / Imu | 雷达驱动 | 原始传感器 |
| `/livox/imu_si` | Imu | `a3d_imu_si` | 加速度换算成 m/s²（g 单位是板上实测出来的） |
| `/lio/odometry` `/lio/local_map` | Odometry / PointCloud2 | `fast_lio` | 位姿 + 15 m 球局部图 |
| `/a3d/status_raw` `/a3d/motion_setpoint_raw` | String / Twist | `a3d_e_node`（被 remap） | 上游原始输出 |
| `/a3d/status` `/a3d/sectors` `/a3d/ssmap` | String / Float32MultiArray / PointCloud2 | **`a3d_pc_telemetry`** | PC 侧契约 |
| `/odom` `/odom/status` | Odometry / String | `a3d_pc_telemetry` | bag 与健康度 |
| `/a3d/motion_setpoint` | Twist | **`a3d_pc_telemetry`**（唯一发布者，带门控） | 给底盘桥 |
| `/a3d/clear_map` | `std_srvs/Trigger` | `a3d_pc_telemetry` | **复位**：重启 LIO+A3D-E、归零地图、作废旧目标 |
| `/goal_pose` | PoseStamped | `web_ui` | 目标 |
| `/gnss/fix` `/gnss/status` | NavSatFix / String | `a3d_gnss_fix` | GNSS（固定 1 Hz） |

### 8.2 常用命令

```bash
./run_a3de.sh --check              # 只预检
./run_a3de.sh --no-pc              # 不推 PC
./run_a3de.sh --no-chassis         # 不接底盘（只验 LIO + 算路）
./run_a3de.sh --no-gnss            # GNSS 串口没插
./run_a3de.sh --stop               # 全停（含 0 残留检查）
tail -f .a3d_run/lio.log           # LIO
tail -f .a3d_run/a3d.log           # A3D 决策
tail -f .a3d_run/telemetry.log     # 门控/目标回显
cat /sys/class/thermal/thermal_zone0/temp   # 温度
```

### 8.3 自检（不用硬件，可在 PC/板子上跑）

```bash
WS=~/work_space_A3DE/host_stack bash tools/a3de_selftest/run_gate.sh      # 门控 4/4
WS=~/work_space_A3DE/host_stack BAG=~/work_space_A3DE/bags/<n>/bag \
  bash tools/a3de_selftest/run_e2e.sh                                     # 契约 11/11
```

### 8.4 本轮（2026-12-06，架空）实测记录

| 项 | 结果 |
|---|---|
| `host_stack` 编译 | 5 个包，**152 s** |
| 启动全程 | 9 个步骤全 ✔，约 45–50 s |
| LIO 初始化 | `IMU Initial Done` → `g_lio=(0.895, 0.037, −9.768)`，`\|g\|=9.81`，**倾角 5.2°** |
| 安装角补偿 | `map→base_link` RPY = **(−0.004, 0.004, −0.001) rad** = 0.23°/0.23°/0.06° |
| 目标下发 | `{"ok":true,"confirmed":true}` → A3D 进 `NAVIGATE theta=+270° vR=0.89` |
| 底盘指令 | 串口抓到 `OK V 0.286 -0.286` → `OK V -0.286 0.286`（原地对准） |
| 急停 | 串口立刻 `OK STOP`；`telemetry.log` 出现"检测到停机闩锁 → 只发零速" |
| 清图 | `{"ok":false,"reason":"lio_no_grid"}`（预期） |
| 录 bag | 16 话题，5 s ≈ 19 MB |
| 推 PC（模拟） | 10 s 收到 11 次 push（≈1 Hz，0 错误），载荷含 `mission.goal` |
| Ctrl-C 停止 | 0 残留节点 |

### 8.5 还必须在实地确认的（架空测不出来）

1. **LIO 在室外平地的漂移**（现有 bag 最长直线只有 3 m，评不出来）。
   建议先录一段 ≥50 m 直线/绕圈 + GNSS，用 `tools/a3de_selftest/` 复算。
2. **`proc_ms` 在实地的走势**（架空时已是 p95 65 ms；草地/坡面会更重）。
3. **GNSS 固定 1 Hz 下目标方位校正的平滑度**（`gnss_hold=3.0` 已按 1 Hz 调）。
4. **长跑内存**：`fastlio` 的 RSS 是否在 10 min 内进平台期。
5. 履带打滑下的 `predict_v_scale` / `predict_w_scale` 标定。
