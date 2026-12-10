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
| **GNSS 导航图** | 北朝上的轨迹图：**机器人画成箭头（带头朝向）**、目标画成黄圈；「🎯 手动指定导航点」按下后在图上点一下即可下发目标 |
| **2.5D localmap 俯视** | 右边那块：局部图按**高程**上色（低=蓝 → 高=红），1 Hz 刷新，带色标/比例尺/5 m 网格 |
| 清空地图 | 搬运后复位：清轨迹 + 作废旧目标 + 重置朝向基准（见下面"搬车之后"） |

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

### GNSS 导航图：朝向、选点、搬车之后怎么办

**朝向**：机器人画成蓝色三角箭头，指向板端 `/a3d/status` 的 `yaw`（图坐标系，
x 东 y 北，北朝上 ⇒ 箭头朝屏幕上方 = 朝北）。箭头下面一行会写
`朝向 +125° · 航迹角 +123° · 帧旋转差 +2° 已补偿`：

* `航迹角` = 最近一段 ≥1 m 的直线 GNSS 位移方向（实测，不依赖板端）；
* `帧旋转差` = 板端 yaw 与航迹角之差。板端 `initial_psi`（开机那一刻车头朝哪）
  没有磁力计只能靠"直行标定"得到，没标定时这个差能到 ±180°——PC 会**自动把它
  补到显示上**（只影响显示，不改板端状态），并在差 >20° 时提示
  `initial_psi 可能没标定`。板端 `gnss_psi_auto` 标定成功后这个差自己会回到 0。

**手动指定导航点**：点「🎯 手动指定导航点」（按钮变黄、光标变十字），在图上点
一下 → 立刻按那一点的经纬度下发目标（和填经纬度走同一条 `/goto` 链路），
成功后自动退出选点模式。`Esc` 或再点一次按钮取消。取点和画图用**同一套几何**，
所以"点哪打哪"（像素→经纬度→米的往返误差 < 1 cm，见自测）。

**搬车之后**：能不能自动知道新朝向？分两种：

| 情形 | 朝向 | 位置 |
|---|---|---|
| 不断电搬动（含搬起来转身） | **陀螺一直积分着，朝向是准的**（只有转动才被积分，平移不影响） | odom 不知道被搬过 ⇒ 位置废了，必须复位 |
| 清空地图 = 复位重启（`a3d_e_node` + `a3d_odom` 都重启） | 基准重置，`yaw` 从当前朝向重新起算 | 以当前位姿为新原点 |

所以流程是：**搬稳 → 点「清空地图」（二次确认）→ 等 ~12 s 到 "A3D-E enabled"
→ 用「🎯 手动指定导航点」重新给目标**。点完清空地图，PC 会同时：

1. 清掉轨迹线和旧目标标记；
2. 把米制原点作废、由下一个 GNSS fix 重新取（否则 `/goto` 的米制坐标会整体平移
   —— 之前用 `trail[0]` 当原点踩过这个坑）；
3. 把朝向补偿值归零，等新的航迹样本重新估算。

### 2.5D localmap 俯视图（按高程着色，草地上能认出地面）

导航图右边那块是局部图的俯视，**每个 XY 格只留一个 z**，只按高程上色，
不追求和 RViz2 一样。三步流水（对应"新增量点云与旧点云相邻 5×5 加权平均"）：

```
最近几帧原始点 ──①每格取 p35 分位──▶ 粗高度
                ──②5×5 三角权归一化卷积──▶ 抹平草尖/补空格
                ──③与上一轮 zmap 指数加权(α)──▶ 时序收敛到地面
```

| 项 | 做法 |
|---|---|
| ① 每格统计量 | **p35 分位**（`--map2d-cell-stat`）。取 max 等于把草高当地形；低分位偏向地面（草叶在它上方） |
| ② 邻域加权 | **5×5 三角权**（1,2,3,2,1 可分离，`--map2d-smooth`）归一化卷积：空格由邻域补上，草缝/稀疏区不再留洞 |
| ③ 时序加权 | `z ← (1-α)·旧 + α·新`，**α=0.35 ≈ 3 帧 ≈ 1.5 s**（`--map2d-alpha`）。同一格被反复观测后收敛到地面，偶尔漏进来的草尖/人腿被时间平均掉 |
| 对齐 | 窗口原点**吸到 res 的整数倍**，旧图按世界格平移过来 —— 车一走窗口就挪，不对齐会把地面抹成台阶 |
| 数据 | "新观测"= 最近 `--map2d-new-frames`（默认 4）帧**未去重的原始点**；去重后的 `chunks` 同一格只留第一次，做不了时序融合 |
| 栅格/传输 | 0.2 m 格、±12 m 见方；`int16` 毫米，空格哨兵 `-32768`；`/localmap2d` + `/localmap2d.bin` |
| 中心/刷新 | 中心 = 最新一帧点云中值（≈ 车在哪）；**1 Hz**（`--map2d-hz`），点云没变就不重算 |
| 没做的 | 地面分割、插值、多层（一个格只有一个 z，桥/树枝会把下面盖住）|

**草地效果（离线合成，每格每帧 1 个点、50% 是草叶，真值地面 z=0）**：

| 策略 | 地面误差 均值 | p95 |
|---|---:|---:|
| 老：每格取 max z | 6.6 cm | **16.8 cm**（草高就是地形，整张图麻点）|
| ① p35 单帧 | 4.2 cm | 16.0 cm |
| ①+② p35 与 5×5 | 4.0 cm | 8.0 cm |
| ①+②+③（默认） | **3.9 cm** | **6.5 cm** |

点越密效果越好（每格每帧 16 个点时：15.4/17.9 cm → **0.9/2.6 cm**）。
回归测试见 `tools/a3de_selftest/test_pc_nav.py`（四档策略逐一对比较）。

> 看**障碍顶部**用 `--map2d-cell-stat max`：p35 偏低是为了找地面，
> 一面墙在它眼里的高度是"35% 的返回低于这个高度"，不是墙顶。

板端要**把桥接指到这张图**（`tools/run_a3de.sh` 已经这么写了）：

```bash
ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099 \
    --cloud-topic /a3d/local_map --rate-div 1
```

> 不指的话 `--mode auto` 会退到 `/livox/lidar` 的 CustomMsg —— PC 收到的是一帧帧
> **雷达原始点**（雷达系、没配准），"2.5D 俯视"就只是一帧扫描，不是地图。

**离线自测**（没有板子也能验这个界面）：

```bash
python3 a3d_pc_win.py --no-data            # 另开一个终端
# 浏览器：
http://127.0.0.1:8099/?demo=1              # 假轨迹+假目标，看界面长什么样
http://127.0.0.1:8099/?demo=1&yaw=0        # 让机器人"朝东"，看箭头转不转
http://127.0.0.1:8099/?selftest=1          # 32 条几何/朝向断言，页面底部出 PASS/FAIL
```

仓库里还有一条无人值守的像素级验证（headless Chromium 截图 + 按像素反推箭头
指向，四个象限逐个比）：

```bash
python3 tools/a3de_selftest/check_pc_nav_ui.py
python3 tools/a3de_selftest/test_pc_nav.py        # 米制原点 / 点哪打哪 / 高程栅格（不需要浏览器）
python3 tools/a3de_selftest/test_clear_map_bench.py  # 「清空地图」整条链（web_ui/遥测/pkill）
```

`check_pc_nav_ui.py` 会**真的**往数据口灌一帧 2 万点的假点云（院子 + 墙 + 台阶），
再抓页面 DOM 确认俯视图真的画出来了（`121×121 格 · 填 N 格`），然后截图按像素
反推箭头指向（四个象限）和标记位置（偏差 1.4 px）。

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
