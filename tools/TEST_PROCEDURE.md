# 完整测试指令（寻路 / 探索 / PC 显示）

> ⚠️ **已过时（2026-11）**：本文档基于 `run_stack.sh` + Nav2 + slam_toolbox 那套流程，
> 而 Nav2 / slam_toolbox / 2D 建图**已从项目中删除**。现在导航与探索全部由 A3D 完成。
>
> 请改用 **`A3D_RUNBOOK.md`**；启动只有一条命令：`./run_a3d.sh --pc <PC的IP>`。
> `run_stack.sh` 已废弃，只把参数转发给 `run_a3d.sh`。

> 所有命令在**开发板**上执行（新终端已自动 `source`）。PC 端单独一节。

## 0. 一键启动（推荐）

```bash
cd ~/work_space_A3DE
./run_stack.sh --dry-run        # 先空跑：底盘只打印不动作，确认链路
# 确认无误后再真跑：
./run_stack.sh                  # 底盘真实驱动
```

脚本会**按顺序**启动并逐步校验，每步打印 ✔/✘：

```
0. 硬件检查       eth0=192.168.1.5 / 雷达可达 / 串口存在
1. 雷达驱动       → /livox/lidar 有数据
2. FAST-LIO      → /Odometry 有数据
3. 建图          → /scan、/map 生成
4. TF            → map→base_link 就绪
5. Nav2          → controller_server active
6. 底盘桥        → /cmd_vel 已接上串口
```

日志在 `~/.run_stack/*.log`（`livox / fastlio / navbase / nav2 / chassis`）。
**Ctrl-C 会一次性停掉全部进程。**

> 关键：Nav2 必须在 TF 就绪后再启动，否则 controller_server 会卡在
> `Timed out waiting for transform` 一直 inactive → 收不到目标、车不动。
> `run_stack.sh` 已经处理了这个顺序。

## 1. 验证「能寻路」

另开一个终端：

```bash
source ~/work_space_A3DE/env_ros.sh

# ① 前进 0.8 m
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"

# ② 原地转到朝左（yaw=90°）
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.8, y: 0.0}, orientation: {z: 0.707, w: 0.707}}}}"

# ③ 回原点
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

同时看底盘在收什么：
```bash
tail -f ~/.run_stack/chassis.log
# 正常应看到：[dry-run] TX F,130   或   TX F,130 ← 底盘 OK F 130
```

**车不动时按这个顺序查**（全部在板子上）：

```bash
# a. 底盘桥在不在？有没有报错？
ps aux | grep cmd_vel_uart | grep -v grep
tail -20 ~/.run_stack/chassis.log

# b. Nav2 是不是 active？（不是 active 就不会规划/发速度）
ros2 lifecycle get /controller_server      # 要显示 active

# c. 有没有速度指令出来？
ros2 topic hz /cmd_vel                     # 有目标时应 >10 Hz

# d. 串口能不能通（手动发一条）
printf '?\\n' | timeout 2 cat > /dev/ttyACM0; timeout 2 cat /dev/ttyACM0   # 应回 STATUS ...
```

> 注意：`cmd_vel_uart.py` 和别的脚本会**抢同一个串口**，同一时间只能有一个进程占用
> `/dev/ttyACM0`。用 `run_stack.sh` 启动就不要再手动起第二个。

## 2. 验证「自主探索 + 回原点」

```bash
# 先空跑看目标点算得对不对（不动车）
ros2 run a3d_bringup explore_return.py --dry-run

# 正式跑
ros2 run a3d_bringup explore_return.py
```

行为：在 `/map` 上找前沿 → 交给 Nav2 逐个点走 → 连续 20 s 没有新前沿 →
导航回原点 (0,0)，日志打印「✔ 已返回原点，探索完成」。

也可以从 **PC 网页按钮**触发（需先按第 3 节配对）：
`▶ 开始探索` / `⌂ 返回原点` / `■ 停止`。

## 3. PC 端显示（Windows）

```bash
# 板子：开热点
sudo ~/work_space_A3DE/start_hotspot.sh      # SSID A3D-ROBOT / 密码 a3d12345 / 板子 10.42.0.1

# 板子：推状态 + 点云/地图/位姿（两个终端）
python3 ~/work_space_A3DE/web_ui.py --push-to http://<PC的IP>:8099/push
~/work_space_A3DE/bridge_tx.sh <PC的IP>
```

PC 上：
```powershell
pip install numpy
python a3d_pc_win.py            # 会打印本机 IP 和板子上要执行的命令
# 浏览器 http://127.0.0.1:8099/
```

页面：**紧急停机 + 状态卡** → **3D 点云**（可存 PCD）→ **Nav2 俯视图 + 三个控制按钮**。

> 板子启动 `web_ui.py` 时会打印
> `[push] 本机在到 PC(10.42.0.x) 的链路上是 10.42.0.1`
> —— 用这一行确认 PC 学到的板子 IP 是对的（PC 页面上"板子"字段会显示同一个地址）。

## 4. 一次完整的推荐顺序

```bash
# 终端 1（板子）
cd ~/work_space_A3DE && ./run_stack.sh --dry-run     # 先空跑验证
# 确认 chassis.log 里有 F,xxx 输出后 Ctrl-C，改成真跑：
./run_stack.sh

# 终端 2（板子）—— 验证寻路
source ~/work_space_A3DE/env_ros.sh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"

# 终端 3（板子）—— 看底盘
tail -f ~/.run_stack/chassis.log

# 都正常后再上探索
ros2 run a3d_bringup explore_return.py
```

## 5. 常见现象对照

| 现象 | 原因 | 处理 |
|---|---|---|
| 车完全不动，`chassis.log` 没内容 | 底盘桥没启动 | 确认 `ps aux \| grep cmd_vel_uart` |
| `chassis.log` 有 `F,xxx` 但车不动 | 串口被别的进程占用，或底盘没上电 | `fuser -v /dev/ttyACM0`；`lsusb` 看 CH340 |
| Nav2 不 active | 起来时 TF 没就绪 | 用 `run_stack.sh`（它保证顺序） |
| `/cmd_vel` 没数据 | 没发目标 / 规划失败 | 先 `ros2 topic hz /cmd_vel`，再查 nav2 日志 |
| 机器人位置在白色区域外 | 俯视图上下颠倒（已修） | 更新 `a3d_pc_win.py` |
| PC 点按钮报 10061 | 板子 IP 探测错了（已修） | 更新板子 `web_ui.py`，重启后看 `[push]` 那行 |
| 热点自己掉了 | NM 切回原 WiFi | `ip -4 -br addr show wlan0` 确认是 10.42.0.1 |
