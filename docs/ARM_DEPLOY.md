# 部署到 Ubuntu ARM 开发板

> 目标：把 `ugv_tracked_sim` 从当前的 x86_64 开发机迁移到 **Ubuntu arm64** 开发板
> （RK3588 / Jetson / 树莓派等），用同一份源码、同一套 CMake 构建并运行。

---

> **只在实车上跑 A3D-E？** 不需要 Gazebo：见
> **[src/a3de_deploy/README.md](../src/a3de_deploy/README.md)**。车上工作区只编
> `a3d_nav` + `a3de_deploy`，本文件剩下的内容只在需要板上复现仿真时才用。

## 0. 结论

- **推荐原生编译**：在 ARM 板上安装 ROS 2 + `ros_gz` 后，直接 `./build.sh`。本工程 4 个包已统一为 `ament_cmake`，Python 包使用 `ament_cmake_python`，没有 x86 专用汇编/指令集，也没有写死路径。
- **不推荐交叉编译**：Gazebo 与 `ros_gz` 的 vendor 库（gz-sim / gz-rendering / Ogre2）依赖复杂，交叉工具链问题远多于收益；原生编译 + 板上验证更稳妥。
- 推荐组合：**Ubuntu 24.04 arm64 + ROS 2 Jazzy + Gazebo Harmonic（ros_gz）**。本工程在 **Ubuntu 26.04 x86_64 + ROS 2 Lyrical + Gazebo Jetty** 上开发验证；Lyrical/Jetty 的 arm64 包需先用 `apt-cache policy` 确认。

---

## 1. 四个包的构建方式

| 包 | 类型 | 说明 |
| --- | --- | --- |
| `ugv_description` | ament_cmake，资源包 | 只安装 `urdf/rviz`，无编译 |
| `ugv_gazebo` | ament_cmake，资源包 | 安装 `worlds/launch/config/models` 与 Python 脚本 |
| `livox_mid360_sim` | ament_cmake，C++ | C++17 点云清洗节点，链接 `rclcpp`/`sensor_msgs` |
| `a3d_nav` | ament_cmake + ament_cmake_python | 纯 Python 算法、节点、绘图工具 |
| `a3de_deploy` | ament_cmake + ament_cmake_python | **实车部署层**（launch/参数/里程计/自检/systemd），只在车上需要 |

Python 包不再依赖 `setup.py`/`entry_points`：CMake 用 `ament_python_install_package()` 安装到 `lib/python3.x/site-packages`，并用 `scripts/` 下的三个薄封装提供 `a3d_node`、`plot_a3d_run`、`plot_a3d_debug` 可执行文件。这样在 Python 3.10（22.04）、3.12（24.04）、3.14（26.04）上安装布局一致。

---

## 2. 环境选择

| Ubuntu | ROS 2 | Gazebo（ros_gz） | 状态 |
| --- | --- | --- | --- |
| 26.04 arm64 | Lyrical | Jetty | 与开发环境一致；先确认 arm64 包可用 |
| 24.04 arm64 | Jazzy | Harmonic | **推荐**，arm64 生态最完整 |
| 22.04 arm64 | Humble | Fortress | CMake 兼容；SDF 1.11 世界与部分插件未验证 |

检查 arm64 包是否存在：

```bash
dpkg --print-architecture          # 应为 arm64
uname -m                           # 应为 aarch64
apt-cache policy ros-${ROS_DISTRO}-ros-gz
apt-cache policy ros-${ROS_DISTRO}-ros-gz-sim
```

若 `ros-${ROS_DISTRO}-ros-gz` 没有 arm64 候选版本，优先换到 Ubuntu 24.04/Jazzy；仍不行再考虑源码编译 Gazebo（耗时长、内存要求高）。

---

## 3. 安装依赖

```bash
sudo apt update
sudo apt install -y \
  ros-${ROS_DISTRO}-ros-gz \
  ros-${ROS_DISTRO}-xacro \
  ros-${ROS_DISTRO}-robot-state-publisher \
  ros-${ROS_DISTRO}-rviz2 \
  python3-numpy python3-matplotlib python3-pil \
  build-essential cmake git

# 可选：定位/导航扩展
sudo apt install -y ros-${ROS_DISTRO}-robot-localization \
                    ros-${ROS_DISTRO}-nav2-bringup
```

如果提示缺少 `ament_cmake_python`：

```bash
sudo apt install -y ros-${ROS_DISTRO}-ament-cmake-python
```

---

## 4. 构建

```bash
# 1. 拷贝/克隆工程到板子上（路径随意，不要有写死的绝对路径）
cd ~/ugv_tracked_sim

# 2. 环境自检（ROS、gz、Python、依赖包）
./scripts/check_env.sh

# 3. 构建（默认 Release，最多 4 个并行任务）
./build.sh

# 4. 每开一个新终端都要 source
source install/setup.bash
```

4 GB 内存的板子（如部分 RK3588 型号）：

```bash
JOBS=2 ./build.sh
# 必要时加 swap：
sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
```

只构建部分包 / 调试构建：

```bash
./build.sh --packages-select a3d_nav livox_mid360_sim
BUILD_TYPE=Debug ./build.sh
```

### 打包到另一块板

`--symlink-install` 会把 `install/` 指回源码目录，**不适合整体拷贝**。需要可搬运的安装树时：

```bash
SYMLINK_INSTALL=0 ./build.sh
```

然后把 **源码 + install/** 一起拷贝，并在目标板 `source install/setup.bash`。更稳妥的做法仍是目标板原生编译。

---

## 5. CMake 为 ARM 做的可移植设计

- `cmake_minimum_required(VERSION 3.16)`：覆盖 Ubuntu 22.04/24.04/26.04 自带 CMake。
- 未指定构建类型时默认 **Release**，避免嵌入式板上无优化运行；也可用 `colcon_defaults.yaml` / `BUILD_TYPE` 覆盖。
- 不使用 `-march=native`、SSE/AVX intrinsics 或任何 x86 专用代码。
- C++ 目标显式 `cxx_std_17`，只开 `-Wall -Wextra -Wpedantic`（GCC/Clang 可用时）。
- `sensor_msgs` 链接做三层回退，兼容不同 ROS 2 发行版的 rosidl 导出方式：
  `${sensor_msgs_TARGETS}` → `ament_target_dependencies` → `sensor_msgs__rosidl_typesupport_cpp`。
- 资源包用 `install(DIRECTORY ... USE_SOURCE_PERMISSIONS)`，安装树可整体搬迁。
- Python 包用 `ament_python_install_package()`，不依赖 setuptools 的 console_scripts；脚本入口是薄封装，任何 Python 3 小版本都能用。
- `build.sh` 自动识别 `lyrical`/`jazzy`/`humble`，检查核心依赖，限制默认并行数，避免小内存板 OOM。

---

## 6. 运行

### 无界面（推荐，尤其是 SBC）

```bash
ros2 launch ugv_gazebo sim.launch.py headless:=true
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false \
  world:=a3d_course.sdf goal_x:=22 goal_y:=0
```

Gazebo 的渲染在无 GPU 直通时走 llvmpipe，必要时显式指定：

```bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
```

### 带 GUI

仅在带桌面的板子上尝试；Mali/Panfrost 驱动可先检查 `glxinfo -B`。若黑屏/极慢：

- 用 `headless:=true` 跑算法，GUI 在开发机上开；
- 或降低雷达线数/分辨率（见 §7）；
- VMware/远程桌面/X11 转发通常不适合跑 Gazebo GUI。

### 运行 A3D / 出图

```bash
ros2 run ugv_gazebo sim_selftest.py
ros2 run a3d_nav plot_a3d_debug --help
```

---

## 7. 性能调优（ARM）

x86 开发机实测：A3D 单帧 40–70 ms（含局部地图 + DBSCAN + SVD），10 Hz。ARM 上先按下面顺序降负载：

| 参数 | 默认 | ARM 建议 |
| --- | --- | --- |
| `n_sectors` | **24**（当前） | ARM 上先降到 20 或 16 |
| `cell_size` | 1.0 m | 1.5 m（M 从 7 降到 5） |
| `r_max` | 8.0 m | 6.0 m |
| `min_points` | 10 | 8 |
| `dbscan_enabled` | true | false（先保实时） |
| `map_res` | **0.15 m**（当前） | 0.20 m |
| `map_window` | 20 s | 10–15 s |
| `debug_dir` | '' | 保持空（关闭快照） |
| `rviz` | true | false |

其他建议：

```bash
export OPENBLAS_NUM_THREADS=1     # 小矩阵 SVD，多线程反而有开销
export OMP_NUM_THREADS=1
sudo cpupower frequency-set -g performance   # 若内核支持
```

雷达线数在 `src/ugv_description/urdf/ugv.urdf.xacro` 的 `<samples>`/`<vertical>` 中，640×32 是精度与负载的折中；ARM 上可先降到 480×24。

---

## 8. 交叉编译（不推荐）

CMake 本身是 cross-friendly 的，但本工程依赖：

- `ros_gz` 的 vendor 包（`gz_sim_vendor`、`gz_rendering_vendor`、`gz_ogre_next_vendor` 等）；
- Gazebo 运行时的 Ogre2/EGL 与驱动；
- Python 扩展（numpy）与目标板 ABI。

这些让交叉编译的维护成本很高，且最终仍需在板上验证。**建议直接原生编译**。若确有 CI 需求，可只交叉编译 `livox_mid360_sim` 这类纯 C++ 包，Gazebo/Python 部分在目标板构建。

---

## 9. 部署校验清单

```bash
# 1. 环境
./scripts/check_env.sh

# 2. 构建 + 单元测试
./build.sh
source install/setup.bash
colcon test --packages-select a3d_nav
colcon test-result --verbose          # 17 项 pytest 全过

# 3. 基础仿真
ros2 launch ugv_gazebo sim.launch.py headless:=true
ros2 run ugv_gazebo sim_selftest.py   # 应 PASS

# 4. A3D
ros2 launch a3d_nav a3d_demo.launch.py headless:=true rviz:=false
ros2 topic hz /livox/lidar/points     # ~10 Hz

# 5. 工具入口
ros2 run a3d_nav plot_a3d_debug --help
ros2 run a3d_nav plot_a3d_run --help
```

---

## 10. 常见问题

| 现象 | 处理 |
| --- | --- |
| `ros-*-ros-gz` 无 arm64 候选 | 换 24.04/Jazzy；或源码编译 Gazebo（注意内存） |
| `colcon` 报找不到 `ament_cmake_python` | `sudo apt install ros-${ROS_DISTRO}-ament-cmake-python` |
| `ros2 run a3d_nav ...` 报 `No module named a3d_nav` | 先 `source install/setup.bash`；不要在未 source 的 shell 里直接跑 |
| Gazebo 启动黑屏/崩溃 | `headless:=true`；`LIBGL_ALWAYS_SOFTWARE=1`；检查 Mali/Panfrost 驱动 |
| 编译 OOM / 卡死 | `JOBS=2`、加 swap、关闭 GUI 与其他 ROS 节点 |
| `gz sim` 报 world/SDF 版本错误 | Jetty 支持 SDF 1.11；Fortress 需降级 world 的 `sdf version` 并核对插件名 |
| 仿真很慢、RTF < 0.5 | 按 §7 降参；优先关闭 GUI/DBSCAN/快照 |
| 安装树拷到另一块板后找不到文件 | 用 `SYMLINK_INSTALL=0` 重新构建并整体拷贝，或目标板原生编译 |

---

## 11. 参考

- ROS 2 官方安装文档（Ubuntu arm64）：`https://docs.ros.org/`
- `ros_gz`：`https://github.com/gazebosim/ros_gz`
- colcon defaults：`COLCON_DEFAULTS_FILE`，见 `colcon-defaults` 文档
- 本工程构建入口：[build.sh](../build.sh)、[colcon_defaults.yaml](../colcon_defaults.yaml)、[check_env.sh](../scripts/check_env.sh)
