# 怎么看 local-map（bag 回放可视化）

> 2026-11-30 14:40–14:46 那 5 段测试 bag（`a3d_20261130_144004/144117/144251/144427/144606`）
> 已经全部渲染好，直接打开看就行；下面的命令对任何 A3D bag 都适用。

---

## 一、最快：直接看图（已生成）

每段 bag 目录下都有 `mapview/`：

```
bags/a3d_20261130_144004/mapview/
├── a3d_20261130_144004_topmap.png     俯视高程图 + 3D 透视 + 机器人/轨迹/目标
├── a3d_20261130_144004_split.png      ★ 地面（灰） vs 结构（红）拆分，右图只画地面薄片
├── a3d_20261130_144004_overview.png   六联诊断（噪声-距离 / z 极差直方图 / 可用方向 / 规模 / 轨迹 / 24 扇区）
├── a3d_20261130_144004_strip.png      俯视时间胶片
└── a3d_20261130_144004_anim.gif       动画：看地图怎么建起来
```

**先看 `_split.png`**：左边灰的是地面、红的是墙/树等结构；右边只画地面。
地面那一侧应该是**一张连续的薄片**，如果出现重影/断裂，才是真的"地图糊了"。

## 二、交互式：真 rviz2（本板已确认可用，OpenGL 3.3 / 1920×1080）

**★ 最省事：菜单选包**（脚本会列出所有 bag，选完自动换包，默认 3D）：

```bash
~/work_space_A3DE/A3D-E_navigation/scripts/view_bag.sh          # 菜单选包 → 3D 拖拽查看
~/work_space_A3DE/A3D-E_navigation/scripts/view_bag.sh 2        # 直接选第 2 号
~/work_space_A3DE/A3D-E_navigation/scripts/view_bag.sh 20261209_162605
~/work_space_A3DE/A3D-E_navigation/scripts/view_bag.sh --list   # 只列 bag
~/work_space_A3DE/A3D-E_navigation/scripts/view_bag.sh --stop   # 停掉正在看的
```

菜单里每行是 `序号 | 名字 | 时长 | 大小 | V2/V3 | 帧提示`；选包时如果已经有一个回放在跑，
它会先把旧的收掉（两个 `ros2 bag play` 会各发一份 `/clock`，rviz 会不停重置）。
`--2d` 切俯视，`--rate 0.5` 半速，`A3D_BAGS_DIR=...` 换目录。

**底层一条命令**（回放 + rviz 自动配对，Ctrl-C 一起停）：

```bash
~/work_space_A3DE/A3D-E_navigation/experiments/2026-11-30_outdoor/analysis/view_bag.sh \
    ~/work_space_A3DE/bags/a3d_20261130_144004/bag
```

常用参数：

```bash
view_bag.sh <bag目录> --3d            # ★ 3D 视角（Orbit，左键拖拽旋转）
view_bag.sh <bag目录> --rate 0.5      # 半速，方便看
view_bag.sh <bag目录> --no-rviz       # 只回放，自己再开 rviz
view_bag.sh <bag目录> --cfg my.rviz
view_bag.sh <bag目录> --stop          # 换包前收掉上一次的 bag play / rviz / 标记节点
view_bag.sh                           # 不带参数会列出所有 bag
```

### V3 的包（2026-12-09 起的 `enu` 帧 / `/a3d/local_map`）不用改任何东西

脚本会自动探测两个关键值，打印在第一行（`固定帧=…  点云=…`）：

| 来源 | V2（11-30 那批）| V3（`localmap_v15`，没有 LIO）|
|---|---|---|
| 固定帧 | `map` | **`enu`**（无 GNSS 时是 `odom`）—— 从 `/a3d/status` 的 `odom_frame` 读 |
| 点云话题 | `/a3d/ssmap` | **`/a3d/local_map`**（有就用它；`/a3d/ssmap` 是 `pc_telemetry` 转发给 PC 的同一份）|
| 机器人位姿 | `/a3d/status` 里 `x/y/yaw`（map 系）| 同左，但坐标系是 `enu` |
| FOV 半径 | 1.0–6.0 m | **0.6–6.0 m**（`a3d_params.yaml: r_min/r_max`）|

探测到的帧和话题会写进一份**临时 rviz 配置**（`/tmp/view_bag_*.rviz`）再喂给 rviz2，
所以 `localmap.rviz` / `localmap3d.rviz` 本身不用改，V2/V3 的包共用同一套模板。手动覆盖：

```bash
view_bag.sh <bag目录> --frame odom --cloud /a3d/ssmap --r-min 1.0 --r-max 6.0
```

> 帧选错的表现：rviz 里点云和标记**全空**，Log 面板成片
> `No transform from [enu] to frame [map]`。这时看脚本第一行打印的 `固定帧=` 对不对。

`/a3d/robot_view` 里同时在 `robot_trail` 画**走过的轨迹**（永久保留，life=0），
回放长包时能直接看出这段跑的是直线、绕圈还是原地打转。

### 两个视角配置

| 文件 | 视角 | 用途 |
|---|---|---|
| `localmap.rviz` | `TopDownOrtho` 固定俯视 | 看平面布局、走廊宽度、有没有重影 |
| **`localmap3d.rviz`** | **`Orbit` 自由 3D** | 拖拽看高度、坡面、墙与地面薄片的关系 |

**鼠标操作**（rviz Orbit，跟一般 3D 软件一样）：

| 操作 | 效果 |
|---|---|
| **左键拖拽** | 旋转（绕焦点 Orbit）|
| **中键拖拽** / `Shift`+左键 | 平移焦点（换观察中心）|
| **滚轮** / 右键拖拽 | 缩放 |
| 小键盘 `1` / `2` | 快速切到俯视 / 平视 |

也可以在 **Views 面板**里直接改 `Current View` 的 Class（Orbit / XYOrbit / TopDownOrtho /
FPS / ThirdPerson），**不用重启**。`XYOrbit` 是"绕竖直轴转"的模式，看地形更顺手；
`FPS` 是站在机器人里往前看。

> 点云的显示形式在 `SSMap` 里能改：`Style` 选 `Points`（3D 默认，球形点）、
> `Flat Squares`（屏幕朝向的方片，俯视更清晰）、`Boxes`（立方体，看厚度最直观）；
> `Size (Pixels)` 调 2–8 找一个不糊的；`Color Transformer: AxisColor` + `Axis: Z`
> 就是按高度上色（turbo 色表，深蓝=最低、红=最高）。

### ⚠ 不要把两条命令贴进同一个终端

```bash
# ✗ 错：bag play 会占住前台，Ctrl-C 掉它之后 rviz2 才启动，那时已经没数据源了
ros2 bag play --loop .../bag
rviz2 -d .../localmap.rviz
```

2026-11-30 实际踩到：`ros2 bag play` 在 `…498` 被 SIGINT，rviz2 在 `…501` 才起来 →
窗口是空的。要么用上面的脚本，要么**开两个终端**、先回放再开 rviz。

### 脚本里踩过的三个坑（都已修好，自己手敲命令时也要注意）

| 坑 | 现象 | 正确写法 |
|---|---|---|
| `set -u` + ROS `setup.bash` | `AMENT_TRACE_SETUP_FILES: unbound variable` | source 前后 `set +u` / `set -u` |
| `--clock` 是**频率**不是开关 | `--clock: invalid positive_float value: '<bag路径>'` | `ros2 bag play --clock 100` |
| rviz2 的 `-d` 必须写在 `--ros-args` **前面** | `UnknownROSArgsError` 直接崩 | `rviz2 -d cfg.rviz --ros-args -p use_sim_time:=true` |

> 加 `--clock 100` + `use_sim_time:=true` 是为了让 rviz 接受回放的 `/tf`：
> 不给时钟的话，`/tf` 带的是录制时的 header 时间戳，rviz 会把它们全部当成
> "过去的数据"丢掉（日志里成片 `TF_OLD_DATA`）。虽然 `SSMap` 显示用的是同一个
> `map` 系、不需要 TF，但 `/a3d/markers` 等显示会空。

### 机器人 / FOV 标记（`/a3d/robot_view`）

**为什么要单独做**：`a3d_node` 发的 `/a3d/markers` 用的是 **`base_link`** 帧
（点位在机器人系里算的），而 bag 里只有 `odom→base_link`、`base_link→livox_frame`，
**没有 `map→odom`**。所以 Fixed Frame = `map` 时 `/a3d/markers` **一个都显示不出来**。

`analysis/robot_marker.py` 改从 `/a3d/status`（JSON，x/y/yaw 本来就是 map 系）取位姿，
**全部标记直接发在 `map` 帧，不需要任何 TF**。`view_bag.sh` 会自动把它拉起来。

发布 `/a3d/robot_view`（MarkerArray）：

| ns | 类型 | 内容 |
|---|---|---|
| `robot_body` | **CUBE** | 底盘盒子 0.28×0.19×0.12 m，青色，z 占 0…0.12 |
| `robot_lidar` | **SPHERE** | 雷达位置（195 mm 高），白色小球 |
| `a3d_fov` | TRIANGLE_LIST | **FOV 环带** r=1…6 m × 24 扇区，按 `h` 上色（绿=可通行 / 红=阻挡 / 灰=非候选），半透明 |
| **`tfsf_h`** | CUBE ×N | **TFSH 极坐标直方图**：每扇区一根径向条，**长度 ∝ h_i**（h=1 → 到 r_max，h=0 → 停在 r_min；h=0 的扇区不画条），颜色 red→green |
| `tfsf_h_line` | LINE_STRIP | 把各扇区 h_i 的端点连成曲线 —— 看整体形状最直观（凹形死路会看到"中间塌下去"）|
| `tfsf_gate` | CUBE ×24 | 硬门控指示：`candidates[i]` 为真=绿、假=暗红（在 r_max+0.18 m 处）|
| `a3d_goal_dir` | ARROW | 目标方位 `goal_bearing`（品红）|
| `a3d_fov_ring` | LINE_STRIP | r_min / r_max 参考圆环 |
| `robot_heading` | ARROW | 机器人**真实朝向**（绿色）|
| `a3d_best` | ARROW | A3D **选中方向** `best_path`（红色）|
| `robot_label` | TEXT | `state / dist / v_ratio` |

#### 怎么读 TFSH

`h_i` 是 A3D 的 **Terrain Free Space Histogram（扇区级自由空间）**：
`h_i = Σ TFSI(i,k) / n_usable`，只在"截断后仍可用"的 cell 上平均，`n_usable < 2` 时直接为 0。

* **径向条的长度**就是 `h_i`——所以这个扇形图**本身就是 TFSH**，不是示意图。
  长度 5 m = h 1.0（一路通畅），长度 0 = h 0（被挡或没数据）。
* **条和条之间突然塌下去** = 那个方向被截断（第 0/1 个 cell 就被判立面/超坡度）。
* **整片都是 0** = 雷达盲区或从来没扫到——不是"平"，是"不知道"。
* **红绿配色**沿用 `a3d_node` 的 `r=1-h, g=h`，和 `/a3d/markers` 能对上。

> ⚠ 这里画的只有 **TFSH（24 个扇区各一个 `h_i`）**。更细的 **TFSI（24×5 个 cell 各一个值）**、
> `counts`、`first_bad` 都不在 `/a3d/status` 的 JSON 里，所以回放时拿不到。
> 想要 cell 级的，两条路：① 让 `a3d_node._publish_status` 把 `ti`/`counts` 也带上
> （JSON 会变大，20 Hz 下有代价）；② 离线用 `analysis/replay_eval.py` 从 `/livox/lidar`
> 重算（已有，能出 `valid_cells`/`candidates`，可扩展成 24×5 热力图）。

单独跑（实车实时看也行，不用回放）：

```bash
python3 analysis/robot_marker.py                    # 订 /a3d/status → 发 /a3d/robot_view
python3 analysis/robot_marker.py --z 0.05           # 整体抬高 5 cm
python3 analysis/robot_marker.py --body 0.30,0.20,0.12 --lidar-h 0.195
```

**只显示"当下这一帧"**（2026-11-30 修）：rviz 的 marker 是**永久保留**的，所以
"这一帧没发的 id" 必须**显式 DELETE**，否则会看到上一帧的残影。典型两个来源：

* `h` 掉到 0 的 TFSH 条 —— 以前 h=0 直接 `continue` 不发送，旧条就一直挂着；
* `best_path` 变成 -1 时的红色 `a3d_best` 箭头。

现在每帧都会：① 本帧没再发的 `(ns,id)` 统一发 `Marker.DELETE`；② 所有 marker 带
**0.5 s `lifetime`**（节点停更或挂掉也不会留幽灵）。验证方式是每帧断言
"全部 24 个 `tfsf_h` id 要么 ADD 要么 DELETE、两者不相交"。

> ⚠ `--z` 默认 **0.0**（map 原点），**不是** `a3d_node` 的 `marker_z=-0.35`：
> 实测这几段 bag 的地面薄片在 z≈−0.06…−0.13，用 −0.35 会把整个标记**埋到地面以下**，
> 俯视和 3D 都看不见。地形起伏大时用 `--z` 整体上下挪。

### 配置里已经设好什么

`localmap.rviz` / `localmap3d.rviz`：固定帧 `map`、`/a3d/ssmap`（AxisColor 按 Z 上色，
Best Effort）、**`/a3d/robot_view`（机器人 + FOV）**、背景深灰；
`/a3d/markers` 默认**关掉**（base_link 系、无 TF 看不见，留着只会误导）。滚轮缩放、右键拖动平移；把 `SSMap` 的 `Size (m)` 调大一点更连贯。

> 回放前确认 `a3d_node` / `lower_bridge` 没在跑，否则 `/a3d/ssmap` 会有两个发布者
> （脚本会自动检测并提示）。

## 三、自己重新渲染

```bash
source ~/work_space_A3DE/env_ros.sh
cd ~/work_space_A3DE/A3D-E_navigation/experiments/2026-11-30_outdoor/analysis

# 单个包（输出到 <bag>/mapview/）
python3 map_view.py ~/work_space_A3DE/bags/a3d_20261130_144004/bag/bag_0.db3

# 加动画
python3 map_view.py <bag_0.db3> --gif

# 批量
for b in ~/work_space_A3DE/bags/a3d_20261130_1*/; do python3 map_view.py "$b" --gif; done
```

只读 `/a3d/ssmap` + `/a3d/status`，**不需要 `/livox/lidar`**，一个 55 s 的包约 20 s 渲完。

---

## 四、判读口径（重要，之前踩过坑）

地图 z 直方图里其实是**两样东西叠在一起**：

| | z 位置 | 占比 | 说明 |
|---|---|---|---|
| **地面薄片** | ≈ −0.06…−0.13 m | 29–57% | 这才是"建图质量"该看的 |
| **结构** | +2 … +24 m | 其余 | 墙 / 树 / 建筑；**单元格 z 极差大是应该的** |

> ⚠ **第一次分析的错误**：直接对所有点算"邻域 |Δz|"，量到的几乎全是结构边界，
> 于是反解出 2.4–2.6° 的"水平化角度误差" —— 那个数是错的。筛掉地面带之后，
> 实际只有 **0.54–0.63°**。所以本目录所有脚本一律先取地面带
> （`|z − z_ground| ≤ 0.30 m`，`z_ground` 取 z 直方图里低 60% 分位以下最高的峰）。

同理，A3D 格的 z 极差要分两份看：

* **含结构**那份大（19–42% 超 `max_cell_height_range=0.45`）→ **正确行为**，那本来就该判成障碍；
* **仅地面**那份才是"地图被糊"（M2 要治的）。

## 五、M2 的效果（同口径对比，2026-11-30）

| bag | 地面带占点 | 地面带 A3D 格 z 极差中位 | >0.45 占 |
|---|---:|---:|---:|
| `122621`（M2 **关**）| 33% | **0.344 m** | **18%** |
| `122925`（M2 **关**）| 27% | **0.300 m** | **11%** |
| `144004`（M2 开）| 43% | 0.205 m | 5% |
| `144117`（M2 开）| 42% | 0.211 m | 6% |
| `144251`（M2 开）| 57% | 0.192 m | 1% |
| `144427`（M2 开）| 53% | **0.149 m** | **0%** |
| `144606`（M2 开）| 53% | 0.111 m | 0% |

⇒ 地面薄片的高程一致性好 **1.5–3×**，`>0.45` 的"假障碍"占比从 11–18% 掉到 0–6%。
（场景不同，地面带占比不一样，所以是量级对比而不是严格 A/B；严格的 A/B 是把
同一份数据里的重力源在瞬时/低通之间切换，见 `ab_m2_gravity_lpf.py`，结果 3.05×。）
