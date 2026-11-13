# A3D PC 端（Windows x64 优先）

开发板把**已配准的三维点云** + 状态推给 PC，PC 上网页看 **3D 点云 + 状态 + 紧急停机**。

> **架构**：SLAM（FAST-LIO）与导航（Nav2）全部跑在开发板上，PC 只负责接收和显示，
> 不做任何配准计算。板子发的是 FAST-LIO 输出、已经是 world 世界坐标系下的点云，
> 所以在 PC 上看到的就是拼好的三维地图。

## ⭐ 方案 A：Windows 直接用（推荐，不需要 ROS）

只需要 Python + numpy，**不用装 ROS、不用编译、不用 WSL**。

```powershell
# 1) 装依赖（只需一次）
pip install numpy

# 2) 运行（会打印本机 IP 和板子上要执行的命令）
python a3d_pc_win.py

# 3) 浏览器打开  http://127.0.0.1:8099/
```

然后在**开发板**上执行这两条（把 `<PC的IP>` 换成第 2 步打印出来的地址）：

```bash
# 已配准点云（板子先跑 FAST-LIO；板上按 0.10 m 体素抽稀再发，约 0.7 MB/s）
ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 --rate-div 1

# 状态数据：GNSS / 底盘 / 紧急停机
python3 web_ui.py --push-to http://<PC的IP>:8099/push
```

页面功能：

| 区域 | 内容 |
|---|---|
| 紧急停机 | 红色大按钮，点了立即让底盘发 `S` 停车（经板子 `/estop`） |
| GNSS | 定位状态、卫星数、经纬度、海拔/HDOP、天线 |
| 底盘 / 链路 | `state`、`yaw`、点云帧率、IMU 帧率 |
| **3D 点云** | 鼠标拖拽旋转、滚轮缩放、「复位视角」「俯视」「保存 PCD」 |

点云说明：接收板子发来的 float32 xyz 世界坐标点云，体素去重（默认 0.12 m）后最多保留 40 万点，
CPU 占用很低。PC 端还保留了一个可选的 ICP 模式（`--slam icp`），只有在板子用
`--mode raw` 发原始雷达帧时才需要。

参数：

```
--port 8099         网页端口
--data-port 9099    接开发板数据的端口
--voxel 0.12        去重体素（米），越大越省内存
--max-points 400000
--board 10.42.0.1   板子 IP（默认自动从状态包学习）
--no-data           只开网页，不收雷达数据
```

保存的 PCD 在程序当前目录，可用 CloudCompare / MeshLab 打开。

---

## 方案 B：WSL2 / Linux + ROS 2（PC 侧自己跑 FAST-LIO）

如果 PC 上能装 WSL2 Ubuntu + ROS 2 Humble，可以让 PC **独立跑一套 SLAM**（和板上那套互不影响）：

```bash
# 在 WSL2 Ubuntu 里：
sudo apt install -y ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-ros
bash pc_setup.sh            # 编译：最小 livox 消息包 + FAST-LIO（3~5 分钟）
source install/setup.bash

python3 pc/livox_bridge_rx.py --port 9099        # 接收板子数据 → ROS 话题
ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false
python3 pc/webui_pc.py                           # 网页（含 3D 点云）
python3 pc/save_cloud.py --out ~/a3d_map.pcd     # 存点云
```

> WSL2 默认 NAT 网络下，板子要主动连 PC 的 WSL IP；若板子连不上，
> 在 Windows 里用 `netsh interface portproxy` 转发 9099 端口，或把 WSL 网络模式设为 `mirrored`。

`src/livox_ros_driver2` 是**只含消息定义**的最小包，不需要 Livox-SDK2、也不用编驱动本体。

---

## 目录说明

```
A3D_PC/
├── a3d_pc_win.py        ⭐ Windows/Linux 通用监视器（无需 ROS）
├── README.md            本文件
└── (方案 B 用)
    ├── pc_setup.sh         编译脚本
    ├── src/livox_ros_driver2/  最小消息包
    ├── src/FAST_LIO/           FAST-LIO2（含 ikd-Tree）
    └── pc/
        ├── livox_bridge_rx.py 接收板子数据 → ROS 话题
        ├── webui_pc.py        网页（ROS 版，含 3D 点云）
        └── save_cloud.py      点云存 PCD
```

## 常见问题

| 现象 | 处理 |
|---|---|
| `ModuleNotFoundError: numpy` | `pip install numpy` |
| 网页点云一直"等待点云…" | 板子上的 `livox_bridge_tx.py` 没起，或 `--host` 填的不是 PC 的 IP |
| 点云卡顿 | 板子侧 `--rate-div 3`，或 PC 侧 `--voxel 0.2`、`--max-points 200000` |
| 紧急停机点了没反应 | 板子没跑 `web_ui.py --push-to`，或不在同一网段（页面右上角会显示板子 IP） |
| Windows 防火墙拦截 | 首次运行会弹窗，勾选"专用网络"允许 Python |
| 板子连不上 PC | PC 连的是板子的热点（`A3D-ROBOT`）时，PC 的 IP 一般是 `10.42.0.2` |

## 数据流

```
开发板                                         PC (Windows)
──────                                         ────────────
livox_ros_driver2 ──► /livox/lidar + /livox/imu
        │
        └─ livox_bridge_tx.py ──TCP:9099──►  a3d_pc_win.py ──► 体素累积 ──► WebGL 3D
                                                    ▲
   web_ui.py --push-to ──HTTP:8099/push────────────┘（状态 + 紧急停机转发 /estop）
```
