# SLAM / 导航栈（RK3588 + Livox MID360s + 履带底盘）

> ⚠️ **本文件是历史参考，已部分过时（2026-11）**
> 文中描述的 `pointcloud_to_laserscan → /scan → slam_toolbox → /map → Nav2`
> 这一整套**已经从项目里删除**：
> - `nav.launch.py`、`nav2_light.launch.py`、`nav2_params.yaml`、
>   `pc2scan.yaml`、`slam_toolbox.yaml` 均已删除
> - `package.xml` 里的 `nav2_*` / `slam_toolbox` / `pointcloud_to_laserscan` 依赖也已去掉
> - 导航与探索现在全部由 **A3D** 完成（`/goal_pose` + 24 扇区势场）
>
> 现在请以 `A3D_RUNBOOK.md` 为准，启动只用 `./run_a3d.sh`。
> 下面关于 FAST-LIO、雷达网络、串口的内容仍然有效。

本目录 `ws_lio/` 是在板子上编译的 ROS 2 工作空间，实现：

```
Livox MID360s ──► livox_ros_driver2 ──► /livox/lidar (CustomMsg 10Hz) + /livox/imu (200Hz)
                        │
                        ├──► FAST-LIO2 ──► /Odometry (10Hz) + /cloud_registered + TF camera_init→body
                        │        └──► PCD 落盘（PCD/scans_*.pcd）
                        │
                        └──► pointcloud_to_laserscan ──► /scan (10Hz, base_link)
                                   │
                              slam_toolbox ──► /map (OccupancyGrid 0.05m) + TF map→camera_init
                                   │
                                 Nav2（精简 5 节点）──► /cmd_vel
                                   │
                          cmd_vel_uart.py ──► 底盘 ASCII 指令 F/B/L/R/S
```

## 1. 环境准备（一次性，需 sudo）

```bash
# CPU 调频改 schedutil（默认 performance 会空载满频 2.3GHz，必然过热）
sudo sh -c 'for p in /sys/devices/system/cpu/cpufreq/policy*; do echo schedutil > $p/scaling_governor; done'
# 风扇拉满（默认只在 100/255）
sudo sh -c 'echo 255 > /sys/class/hwmon/hwmon8/pwm1'

# eth0 接雷达：192.168.1.5/32 + 主机路由（WiFi 也是 192.168.1.x，必须用 /32 避免抢流量）
sudo nmcli connection modify "Wired connection 1" ipv4.method manual \
  ipv4.addresses 192.168.1.5/32 ipv4.never-default yes ipv4.routes "192.168.1.176/32"
sudo nmcli connection up "Wired connection 1"
ping -c3 192.168.1.176     # 雷达实测 IP 是 .176（配置文件里原写 .12 是错的）
```

> 雷达驱动的配置文件：
> `~/ws_livox_ros2/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json`
> 其中 `host_ip` 必须 = eth0 地址（192.168.1.5），`lidar_configs[0].ip` = 192.168.1.176

## 2. 编译（GitHub 直连不可用，走国内镜像）

本机访问 github.com 会中断，但 `codeload / api / raw` 和 **gitcode / gitee 可用**：

```bash
cd ws_lio/src
# FAST_LIO ROS2 分支（等价官方 hku-mars/FAST_LIO@ROS2，提交号一致）
git clone --depth 1 -b ROS2 https://gitcode.com/kovo/FAST_LIO.git
cd FAST_LIO
# ikd-Tree 是 git 子模块，浅克隆不会带上，必须单独拉
git clone --depth 1 -b fast_lio https://gitcode.com/gh_mirrors/ik/ikd-Tree.git include/ikd-Tree

cd /home/cat/work_space_A3DE/ws_lio
source ../../env_ros.sh
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release   # 8 核约 2.5 分钟
```

依赖（apt 已装）：`ros-humble-navigation2 / nav2-bringup / slam-toolbox /
pointcloud-to-laserscan / octomap-server / nav2-simple-commander`。

## 3. 启动顺序（分步，每步都可以先看温度）

```bash
source /home/cat/work_space_A3DE/env_ros.sh     # 日志写工作区 + OMP_NUM_THREADS=2

# ① 雷达驱动              温度 ≈48°C
ros2 launch livox_ros_driver2 msg_MID360s_launch.py

# ② FAST-LIO（轻量配置）   温度 ≈58°C
cd /home/cat/work_space_A3DE/pcd && \
  ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false

# ③ 建图 + Nav2            温度 ≈60-62°C
ros2 launch a3d_bringup nav.launch.py        # nav2:=false 则只建图不启导航

# ④ 底盘驱动（把 /cmd_vel 变成串口指令）
ros2 run a3d_bringup cmd_vel_uart.py                 # 真驱动
ros2 run a3d_bringup cmd_vel_uart.py --dry-run       # 只打印（调试用）

# ⑤ 自主探索 + 回原点
ros2 run a3d_bringup explore_return.py               # --dry-run 只算目标不动

# ⑥ 点云存盘（FAST-LIO 自带的 PCD 保存在这个 ROS2 分支里是失效的，用这个替代）
ros2 run a3d_bringup save_cloud.py \
  --topic /cloud_registered --voxel 0.1 --out ~/map.pcd --save-every 30
```

## 4. 实测结果（2026-11-13）

| 环节 | 结果 |
|---|---|
| 雷达 `/livox/lidar` | 10 Hz，约 400 KB/帧，`livox_ros_driver2/CustomMsg` |
| 雷达 `/livox/imu` | 200 Hz |
| FAST-LIO `/Odometry` | 10 Hz，静止时位姿在原点附近（x≈±0.02 m） |
| `/scan` | 9.9 Hz（`cloud_registered_body` 取一层） |
| `/map` | 0.05 m 分辨率，实测 177×237 栅格 |
| Nav2 生命周期 | controller / planner / behavior / bt 全部 **active** |
| 导航目标 → 底盘 | 发 0.5 m 目标，桥连续下发 `F,100`，底盘回 `OK F 100` / `DONE F`（机器人悬空，轮子空转） |
| 稳态温度 | 全部 8 个组件同时运行 **62°C**，大核 60°C（远低于 75°C 被动散热触发点） |
| 点云存盘 `save_cloud.py` | 运行 40 s 存出 11,069 点的 PCD（130 KB），体素 0.1 m 去重 |
| 前沿探索 `explore_return.py` | dry-run 检出前沿簇 14 格 → 目标 (-0.42, 1.17) 距离 1.19 m |

## 5. 踩过的坑（重要）

1. **过热**：默认 `performance` governor 让 8 核空载也跑满 2.3GHz，加上四个重负载同时起 =
   过热重启。必须先用 schedutil + 风扇拉满，然后**分步上负载**。
2. **FAST-LIO 参数不能乱砍**：我一开始把 `filter_size_map=1.0` + `cube_side_length=200` +
   `extrinsic_est_en=false` 一起改，里程计直接发散到 x=-369 m。可用组合是
   `map_en=false` + `pcd interval=200` + `point_filter_num=6` + `max_iteration=2`，其余保持官方值。
3. **nav2 的 `navigation_launch.py` + `use_composition:=True` 在本机静默失败**（一个进程都不起，
   也不报错）。改用自写的 `nav2_light.launch.py`（只 5 个节点，砍掉 smoother /
   waypoint_follower / velocity_smoother）。
4. **ROS 日志目录**：`~/.ros` 在受限会话里写不进去，必须设 `ROS_LOG_DIR` 到工作区（见 `env_ros.sh`）。
5. **FAST-LIO 自带的 PCD 保存是死的**：`pcl_wait_save` 那段在 ROS2 分支里被整段注释，
   `save_to_pcd()` 也没有任何调用点；退出时写的 `pcl_wait_save` 永远是空。
   所以用 `a3d_bringup/scripts/save_cloud.py` 自己累积存盘。
6. **新增配置文件后要重启/复制**：`--symlink-install` 只对编译时已存在的文件建软链，
   新建的 `mid360_lite3.yaml` 要 `cp` 到 `install/fast_lio/share/fast_lio/config/`。
7. **悬空时无法闭环**：轮子空转但车体不动，FAST-LIO 里程计不变，nav2 永远到不了目标点；
   转向会回退编码器（`WARN YAW fallback encoder`）。闭环验证必须在实地上做。

## 6. 与下位机协议的适配

下位机只接受相对动作（`F/B,<mm>`、`L/R,<deg>`、`S`），不支持连续 v/ω，所以
`cmd_vel_uart.py` 采用**分块执行**：每 `step`(默认 0.5 s) 把速度积分成一小段动作发出去，
新指令立即打断上一条。速度很小或断流 `deadman`(0.8 s) 时自动发 `S` 停车。

实测每个 chunk 约 4 字节指令 → `OK F 100` → 0.4 s 后 `DONE F`，节拍稳定。
