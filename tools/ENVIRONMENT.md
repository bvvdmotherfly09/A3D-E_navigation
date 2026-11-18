# 板子端环境与运行手册（RK3588）

> 这份文档专门解决「**命令敲进去却找不到包 / 找不到环境**」的问题。
> 所有 ROS 2 命令**必须先 source 环境**，否则 `ros2 run` 会报 `Package 'xxx' not found`。

## 1. 环境在哪（一次搞清）

| 东西 | 路径 |
|---|---|
| ROS 2 发行版 | `/opt/ros/humble` |
| Livox 雷达驱动工作空间 | `~/ws_livox_ros2`（已编译，含 `livox_ros_driver2`） |
| **本项目 ROS 工作空间** | `~/work_space_A3DE/ws_lio`（含 `fast_lio` + `a3d_bringup`） |
| 统一环境脚本 | `~/work_space_A3DE/env_ros.sh` |

`env_ros.sh` 干了四件事：
```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox_ros2/install/setup.bash
source ~/work_space_A3DE/ws_lio/install/setup.bash
# 另外：ROS 日志写进工作区、OMP_NUM_THREADS=2（省 CPU）
#       ROS_LOCALHOST_ONLY=1（必须！否则 /livox/lidar 谁都收不到，见第 6 节）
```

## 2. 每开一个新终端，先做这一步

```bash
source ~/work_space_A3DE/env_ros.sh
```

验证（应该能列出 `a3d_bringup` 和 `fast_lio`）：

```bash
ros2 pkg list | grep -E "^a3d_bringup$|^fast_lio$"
```

> **已经帮你加到 `~/.bashrc` 了**，所以新开的终端会自动生效。
> 想让当前终端也生效：`source ~/.bashrc`
> 想还原：`cp ~/.bashrc.bak.a3d ~/.bashrc`

## 3. 常用命令（都在 `~/work_space_A3DE` 下）

### 3.1 雷达驱动
```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```
前提：`eth0` 有 `192.168.1.5/32` 且能 ping 通雷达 `192.168.1.176`（见 `SLAM_NAV.md` 第 1 节）。

### 3.2 板子自己跑 SLAM + 导航
```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false
ros2 launch a3d_bringup nav.launch.py                     # 建图 + Nav2
ros2 run a3d_bringup cmd_vel_uart.py --dry-run            # 底盘桥（先 dry-run）
ros2 run a3d_bringup explore_return.py --dry-run          # 前沿探索（先 dry-run）
```

### 3.3 把数据推给 PC（PC 上跑 Windows 监视器时）
```bash
# 方式一：一键脚本（自动 source）
./bridge_tx.sh <PC的IP>            # 例：./bridge_tx.sh 10.42.0.149

# 方式二：手动
source ~/work_space_A3DE/env_ros.sh
ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 --rate-div 2
```

状态推送（PC 网页的状态卡 + 紧急停机按钮用）：
```bash
python3 web_ui.py --push-to http://<PC的IP>:8099/push
```

## 4. 热点与 IP 怎么确认

```bash
# 开热点（会断开当前 WiFi！SSH 会断，之后用 10.42.0.1 重新登录）
sudo ./start_hotspot.sh
#   SSID: A3D-ROBOT   密码: a3d12345   板子: 10.42.0.1

# 关热点，连回原来的 WiFi
sudo ./start_hotspot.sh --stop
sudo nmcli connection up fuzhe-5G

# 当前网络状态
ip -4 -br addr
```

**PC 的 IP 在 PC 上查**：
- Windows：`ipconfig`，找 `默认网关 10.42.0.1` 那块网卡的 IPv4（通常 `10.42.0.2` 或 `10.42.0.149`）
- Linux/macOS：`ip a` / `ifconfig`

**连通性自检**（在板子上）：
```bash
ping -c2 <PC的IP>                                   # 通不通
python3 -c "import socket;s=socket.socket();s.settimeout(3);s.connect(('<PC的IP>',9099));print('9099 OK')"
```

## 5. 常见报错对照

| 报错 | 原因 | 解决 |
|---|---|---|
| `Package 'a3d_bringup' not found` | **没 source 环境** | `source ~/work_space_A3DE/env_ros.sh`（新终端自动生效） |
| `[Errno 111] Connection refused` 连 9099 | PC 上 `a3d_pc_win.py` 没启动 | 先在 PC 上运行它 |
| 连接一直重试 / 超时 | 板子和 PC 不在同一网段 | 看第 4 节；热点模式下 PC 必须是 `10.42.0.x` |
| **话题在，但 `echo`/订阅者永远收不到数据** | **`ROS_LOCALHOST_ONLY` 不是 1**（双网卡同网段坑） | `source env_ros.sh && echo $ROS_LOCALHOST_ONLY` 必须是 `1`；改完 `ros2 daemon stop` |
| `已发 0 帧` 但 PC 显示已连接 | 数据源没起来（雷达/FAST-LIO），**不是网络问题** | `./tools/link_selftest.sh`；看桥接日志的 `源帧=` |
| `点云解析失败: All fields need to have the same datatype` | livox 点云 x/y/z=float32 而 timestamp=float64 | 已修（桥接改用 strided view）；别再用 `read_points_numpy` |
| PC 显示「已连接」后立刻「断开」 | 板子进程退出 / 过热重启 / 热点掉了 | 看 PC 端新加的断开原因；`last -x reboot` 查重启 |
| `Failed to init livox lidar sdk` / `bind failed` | eth0 没有 `192.168.1.5` | `sudo nmcli connection up "Wired connection 1"` |
| 雷达话题没有数据 | 雷达没上电 / 网线松 | `ping 192.168.1.176` |
| 串口不存在 `/dev/ttyACM0` | 下位机没插/没上电 | `ls /dev/ttyACM*` |
| `Address already in use` | 上一轮的进程没退干净 | `./run_a3d.sh --stop` |

## 6. 为什么要 `ROS_LOCALHOST_ONLY=1`（踩过的坑，别再改回去）

板子同时有两个「192.168.1.x」：`eth0=192.168.1.5/32` 接雷达，
`wlan0` 连路由器时也是 `192.168.1.x/24`。雷达还在以 ~3 MB/s 往 eth0 灌 UDP。
这种组合下 Fast DDS 会选到错误的 locator，**消息静默丢失**：

- `ros2 topic list` / `ros2 topic info` 一切正常，能看到话题和发布者
- 但任何订阅者（`ros2 topic echo`、A3D、桥接）都收不到数据
- 表现就是：A3D 不打印 `state=`，桥接一直 `已发 0 帧`，PC 页面空白

板子上所有 ROS 节点都在同一台机器，而 PC 监视器走的是裸 TCP（不用 DDS），
所以强制 `ROS_LOCALHOST_ONLY=1` 没有副作用。真要跨机器用 DDS（例如 PC 上开 rviz）：

```bash
A3D_ALLOW_NETWORK_DDS=1 source env_ros.sh
```
