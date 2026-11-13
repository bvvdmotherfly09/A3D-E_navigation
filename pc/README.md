# A3D PC 端运行包（离线拷贝）

从开发板 U 盘拷到 PC 上运行。分两部分：**接收开发板数据并建图** + **网页查看（含 3D 点云）**。

```
A3D_PC/
├── pc_setup.sh              # 一键编译（最小 livox 消息包 + FAST-LIO）
├── src/
│   ├── livox_ros_driver2/   # 只有消息定义，不需要 Livox SDK（用来反序列化 CustomMsg）
│   └── FAST_LIO/            # FAST-LIO2（ROS2 分支，已含 ikd-Tree 子模块）
└── pc/
    ├── livox_bridge_rx.py   # 接收开发板转发的雷达数据 → 还原成 ROS 话题
    ├── webui_pc.py          # 网页：状态卡 + 紧急停机 + 3D 点云（WebGL）
    └── save_cloud.py        # 累积点云存 PCD
```

## 1. 一次性准备（PC 上）

```bash
# ROS 2 Humble 环境（假设已装）
source /opt/ros/humble/setup.bash
sudo apt install -y ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-ros

# 编译本目录（3~5 分钟）
cd A3D_PC && bash pc_setup.sh
source install/setup.bash        # 之后每个终端都要 source
```

> `src/livox_ros_driver2` 是**只含 CustomMsg/CustomPoint 消息定义**的最小包，
> 不需要装 Livox-SDK2，也不需要编译驱动本体。

## 2. 跑起来（三件事）

### ① 接收开发板数据（PC 起服务，板子连过来）

```bash
python3 pc/livox_bridge_rx.py --port 9099
# 板子侧（开发板上执行）：
#   ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 --rate-div 2
```

`--rate-div 2` 表示点云隔帧发（带宽减半，约 16 Mbps）；WiFi 好可以用 1（全帧 10 Hz）。

### ② PC 侧自己跑 SLAM

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false
# 输出：/Odometry、/cloud_registered（这就是网页要显示的点云）
```

### ③ 网页

```bash
python3 pc/webui_pc.py                 # 浏览器 http://127.0.0.1:8099/
```

页面内容：
- 三个状态卡：紧急停机按钮、GNSS、底盘/雷达
- **3D 点云**：鼠标拖拽旋转、滚轮缩放、「复位视角」「俯视」按钮
- 点云每 2 秒从 `/cloud_info` + `/cloud.bin` 拉取一次（体素去重后，默认 ≤25 万点）

可选参数：`--voxel 0.15`（更稀疏）、`--rate-div 10`（更省 CPU）、`--no-cloud`（只看状态）。
没有 ROS 也能用：`python3 pc/webui_pc.py --no-cloud`。

### ④ 存点云

```bash
python3 pc/save_cloud.py --topic /cloud_registered --voxel 0.1 --out ~/a3d_map.pcd
# Ctrl-C 时再存一次；用 CloudCompare / pcl_viewer / MeshLab 打开
```

## 3. 开发板侧对应命令

```bash
# 板子开热点（SSID A3D-ROBOT / 密码 a3d12345，板子 10.42.0.1）
sudo ./start_hotspot.sh

# 采集状态推给 PC（网页的状态卡 + 紧急停机用）
python3 web_ui.py --push-to http://<PC的IP>:8099/push

# 转发雷达原始数据给 PC（PC 侧跑自己的 SLAM）
ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 --rate-div 2
```

PC 连上 `A3D-ROBOT` 后，用 `webui_pc.py` 启动时打印的 IP（一般 10.42.0.2）。

## 4. 常见问题

| 现象 | 处理 |
|---|---|
| `python3 pc/webui_pc.py` 报 `ModuleNotFoundError: numpy` | `sudo apt install python3-numpy` |
| 网页点云一直"等待点云…" | PC 侧 FAST-LIO 没起，或点云话题名不是 `/cloud_registered`（用 `--cloud-topic` 指定） |
| 点云卡顿/花屏 | 加大 `--rate-div`、`--voxel`，或降低点数上限 `--max-points 100000` |
| `livox_bridge_rx.py` 报没有 CustomMsg | 没 `source install/setup.bash` |
| 紧急停机点了没反应 | PC 与板子不在同一网段，或板子没跑 `web_ui.py --push-to`；网页右上角会显示板子 IP |
| 收不到板子数据 | 板子侧 `--host` 填错（要用 PC 在这个热点里的 IP） |

## 5. 架构

```
开发板                                     PC
──────                                     ────
livox_ros_driver2                          livox_bridge_rx.py  ──► /livox/lidar + /livox/imu
   └─ /livox/lidar + /livox/imu  ──TCP──►      │
        (livox_bridge_tx.py)                   ├─► FAST-LIO ──► /Odometry + /cloud_registered
                                               │                       │
   web_ui.py --push-to ────HTTP────► webui_pc.py ◄─────── 点云订阅 ──────┘
        (状态 JSON)                    ├─ 状态卡 / 紧急停机（转发回板子 /estop）
                                       └─ WebGL 3D 点云 + /cloud.bin
```

两边跑**各自独立**的 SLAM：板子的用于自主导航，PC 的用于建图存档与可视化。
