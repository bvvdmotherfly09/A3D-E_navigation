# 户外实车回放截图（论文用）

2026-12-09 傍晚在**真实户外场地**跑的两段 V3 三层栈（`localmap_v15` + A3D-E + 履带里程计 +
1 Hz GNSS ENU）录包，用本仓库的 rviz2 回放工具（`tools/a3de_selftest/shot_rviz.py`）
自动取景截的图。所有画面都是 **rosbag 回放的原始数据**，没有手工修图。

| 文件 | 内容 |
|---|---|
| `173157_main.png` | 斜俯视主图（轨距 42° 方位 / 仰角 28°）|
| `173157_low.png` | 低仰角图（仰角 12°）：看地形薄片厚度、墙面高度与 FOV 圆盘的关系 |
| `173157_top.png` | 正交俯视：整段轨迹 + 目标方位 |
| `172649_*.png` | 另一段（121 s，地图更密）同样三视角 |
| `manual_20261210_120623.png` | **手动截图**（2026-12-10 12:06，1109×703）：相机角度人工选定，未经自动取景 |
| `manual_20261210_120917.png` | **手动截图**（2026-12-10 12:09，1294×892）：同上 |
| `manifest_173157.json`、`manifest_172649.json` | 场景实测数字 + 相机参数，图注可直接引用 |
| `manifest_manual.json` | 两张手动截图的元数据（尺寸/来源/透明通道检查）|

> 手动截图与 `main/low/top` 不是同一套取景流程（人工拖拽选定），尺寸也不同；
> 图注里如果有相机参数要求，请用手动图自己记录的角度，别套用 manifest 里自动图的值。
>
> 命名：用户原始文件名是 `Screenshot from 2026-12-10 12-06-23.png` / `…12-09-17.png`
> （带空格，`\includegraphics` 里要加引号很麻烦），这里改成 `manual_<YYYYMMDD>_<HHMMSS>.png`；
> 只做了 RGBA→RGB 的无损转换（原图 alpha 全为 255，逐像素比对完全一致），
> 原始文件仍在 `~/Pictures/Screenshots/`，来源记录写在 `manifest_manual.json` 的 `source` 字段。

两段 bag：`173157` 85 s / 点云 5955 → 显示 4416 点 / 轨迹 15.9 m；`172649` 121 s /
点云 7494 → 显示 7356 点 / 轨迹 52.2 m。固定帧 `enu`，回放速率 2×，背景为 rviz 默认深灰。

## 画面里每种元素是什么

| 元素 | 含义 |
|---|---|
| 彩色点云 | 板端在线构建的 **2.5D 局部高程图**（0.15 m 格，半径 15 m 窗口 10 m），颜色 = 高度（turbo 色表：蓝低红高）|
| 青色立方体 | 车体 0.28 × 0.19 × 0.12 m，姿态为真实航向 |
| 白色小球 | Mid-360 光学中心（离地 195 mm）|
| 半透明扇环 | A3D 的 **FOV**：r = 0.6–6.0 m × 24 扇区，颜色按该扇区自由空间 `h_i` 由红(0)到绿(1) |
| 径向条 | **TFSH**（Terrain Free Space Histogram）：每扇区一根，长度 ∝ `h_i`；中间"塌陷"= 该方向在近处就被判为不可通行。`h_i = 0` 的扇区**不画条**（整片空白 = 雷达没扫到或该扇区全被截断，不是"很平"）|
| r_max 外的小方块 | 硬门控 `candidates[i]`：绿=候选方向，暗红=被坡度/立面/截断排除 |
| 绿色箭头 | 车体真实朝向 |
| 红色箭头 | A3D 当前**选中**的行驶方向 `best_path` |
| 品红箭头 | 目标方位 `goal_bearing` |
| 金色球 + `GOAL` | 目标点（ENU 坐标 ≈ (−8.04, 8.83) m）|
| 青蓝色折线 | `robot_trail`：本次回放走过的轨迹 |

## 图注可以直接用这段（中/英）

> **图 x** 实车户外运行的 2.5D 地形图与 A3D 扇区自由空间直方图（TFSH）可视化。
> 回放自 85 s 实测 rosbag（雷达 10 Hz、IMU 200 Hz、编码器 10 Hz、GNSS 1 Hz）。
> 彩色点云为板端在线构建的 2.5D 高程图（格分辨率 0.15 m，显示裁剪 z ∈ [−1, 4] m，
> 共 4416 点）；半透明扇环与径向条分别为 A3D 的扇区自由空间 `h_i` 与 TFSH 柱状图
> （r = 0.6–6.0 m，24 扇区）；青色立方体与金色球为车体与目标点，青蓝折线为行驶轨迹。
> 图 (a) 斜视、(b) 低仰角、(c) 正交俯视，同一时刻、同一帧数据。
>
> **Fig. x** On-vehicle outdoor run: 2.5-D local elevation map and the A3D
> sector-level terrain free-space histogram (TFSH). Replayed from an 85 s field
> rosbag (LiDAR 10 Hz, IMU 200 Hz, wheel encoders 10 Hz, GNSS 1 Hz).
> The colored cloud is the on-board 2.5-D map (0.15 m cells; display-clipped to
> z ∈ [−1, 4] m, 4416 points). The translucent sector ring and radial bars
> visualize A3D's per-sector free space `h_i` and the TFSH (r = 0.6–6.0 m,
> 24 sectors). Cyan box = vehicle, gold sphere = goal, cyan-blue polyline = the
> executed trajectory. (a) oblique, (b) low-elevation, (c) orthographic top view
> of the same instant.

## 怎么重现 / 换别的段

```bash
cd ~/work_space_A3DE/A3D-E_navigation
source ~/work_space_A3DE/env_a3de.sh
export DISPLAY=:0                      # 板子上的桌面（Xwayland）

python3 tools/a3de_selftest/shot_rviz.py \
    ~/work_space_A3DE/bags/a3d_20261209_173157 \
    experiments/2026-12-10_outdoor_v3/figures \
    --views main,low,top --prefix 173157_
```

参数：`--rate 2.0`（回放倍速）、`--bg light`（白底印刷用）、`--keep`（截完不停回放，
方便自己再拖视角）、`--warmup 20`（回放跑多久再截；默认=时长/倍速+4 s，这样轨迹是完整的）。

## 这套截图为什么"不用人看也能对准"

本机是 Wayland 桌面，`ffmpeg x11grab` 抓整屏是**全黑**（合成器不把内容放进 X root），
但 `xwd` 抓**单个 X11 窗口**可用 —— 所以抓的是 rviz2 的 3D 渲染面板子窗口（没有两侧面板）。

取景是闭环算出来的，不靠肉眼：
1. 先从 bag 离线算场景包围盒（点云 1–99 分位 + 轨迹 + 目标）；
2. 起 rviz 抓一张，用**高饱和像素的包围盒**当"内容框"（网格灰、背景灰、文字白都被排除）；
3. 按 内容像素/目标像素 反推距离或正交 Scale，按内容中心偏移修 Focal Point；
4. 迭代到 占比 0.6±0.07、中心偏移 ≤0.05 为止（实测 2–3 次收敛，日志里每轮都打印）。

两个实测坑记在这儿：
* `TopDownOrtho` 的 `Scale` **不是**"视口宽度 = Scale 米"，而是放大倍数
  （Scale 19.6 → 24.6 px/m，7.2 → 9.5 px/m），所以占比 ∝ Scale；
* 回放必须带 `/tf_static`，否则 `SourceV15.on_cloud` 查不到 `base_link ← livox_frame`
  会直接丢掉整帧点云。

## 数据说明（写论文时要交代的三点）

1. **点云是显示裁剪过的**：原始 2.5D 图里含树冠与天空点（`173157` 原始 z 从 −31 到 +47 m），
   直接显示会把视角撑爆。图中只显示 z ∈ [−1, 4] m、半径 ≤ 25 m（5955 → 4416 点）。
   裁剪只影响显示，导航用的是完整图。
2. **图里没有地面真值轨迹**：`robot_trail` 是板端 GNSS-ENU 融合后的位姿，不是 RTK 真值。
   若要画"轨迹 vs 真值"的误差图，需要另录一段带 RTK 的包（或用 `eval_enu_kf.py`
   以 GNSS 为参考算位置误差，见 `V3上实车GAP与部署方案.md` §13.3）。
3. **这两段 bag 是"0.2 Hz GNSS 修正"改造前的固件跑的**（bag 里 `/a3d/status` 没有
   `gnss_d2`/`odom_scale` 字段可作判据）。它们展示的是**感知与规划层的真实输出**
   （2.5D 图 + TFSH + 选中方向），不是定位精度；定位相关的对比数字见
   `V3上实车GAP与部署方案.md` §13.3 的离线评测表。
