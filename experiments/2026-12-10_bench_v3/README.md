# 2026-12-10 实车实测：两条保留的 ROSBAG + 现场截图

> 这一轮跑了十来条包，最后留下两条（`a3d_20261210_145247`、`a3d_20261210_163057`），
> 另外存了 5 张现场截图。本目录把它们**完整留档**：原始 bag 在哪、截图对应哪条包、
> 指标怎么复算、结论是什么。
>
> 量化结论与逐条证据见 [`ANALYSIS.md`](ANALYSIS.md)，一页表格看 [`data/summary.md`](data/summary.md)。

---

## 1. 测试条件

| 项 | bag1 `a3d_20261210_145247` | bag2 `a3d_20261210_163057` |
|---|---|---|
| 录制时间 | 2026-12-10 14:52:47 → 14:56:33（**225.6 s**） | 2026-12-10 16:30:57 → 16:33:50（**173.5 s**） |
| 消息数 | 91 879 | 40 931 |
| 平台 | LubanCat-4 / RK3588，Ubuntu 22.04，ROS 2 Humble | 同左 |
| 栈 | V3（`localmap_v15` 2.5D + P0 偏航 + GNSS ENU EKF，**无 FAST-LIO**） | 同左 |
| 代码版本（按提交时间推断） | `v3-board` @ `e6930b4`（含 2.5D 俯视图；15:15 之后的改动还没进） | `v3-board` @ `17c52e7`（含 15:28 启动朝向协议、16:19「清空地图」修复） |
| 传感器 | Livox Mid-360（10 Hz）+ 雷达 IMU + ATGM336H GNSS（1 Hz）+ STM32 履带 | 同左 |
| GNSS 质量 | 226/226 帧 `fix=1`，卫星中位 **27**（26–28），HDOP 中位 **0.6** | 173/173 帧 `fix=1`，卫星中位 **27**，HDOP 中位 **0.6** |
| 目标点（ENU） | (-30.49, +4.62) m | (-39.87, +5.01) m → t=48.6 s 更新为 (-40.14, +2.46) m |
| 录制 | `ros2 bag record`（22 个话题，见 `bag/metadata.yaml`） | 同左 |
| `/livox/imu` 记录率 | 199.9 Hz | **31.6 Hz**（记录时掉了很多，见 ANALYSIS §6.4） |

坐标系：`enu`（x=东、y=北），`yaw_enu = yaw_odom + psi`，启动协议「车头朝正北 ⇒ `initial_psi=+90°`」。

---

## 2. 数据资产（谁在哪）

原始 bag **不进 git**（2.2 GB），留在板子 `~/work_space_A3DE/bags/`：

| 文件 | 大小 | sha256 |
|---|---|---|
| `bags/a3d_20261210_145247/bag/bag_0.db3` | 1.32 GB | `56a24780867520f35f5248a11302b87d59991266b3b709de86fd40fa587216d4` |
| `bags/a3d_20261210_163057/bag/bag_0.db3` | 999 MB | `ed8b59775c01672235022d9e9815df59f607da1ac5ac48e0f4eae638e31b2a51` |
| `bags/a3d_20261210_1.zip`（两条包打包） | 617 MB | `806f5cd2182f03ecedc119ce42565f53919803e428bc041b5e757409fdada88c` |

> zip 已 `unzip -t` 验证完整（12 文件 / 2 316 251 603 字节）。要拷给别人的话拷这个 zip。

本目录（**进 git，4 MB**）：

```
experiments/2026-12-10_bench_v3/
├── README.md                  # 本文件
├── ANALYSIS.md                # 结论 + 逐条证据
├── analysis/
│   ├── export_csv.py          # bag → 诊断 CSV（点云只留统计量）
│   ├── summarize.py           # CSV → data/summary.json|md
│   └── make_figures.py        # CSV → figures/fig1..5
├── data/
│   ├── csv/                   # 每个包 16 个 CSV，共 3.8 MB
│   ├── summary.json
│   └── summary.md             # 指标总表（脚本生成，勿手改）
└── figures/
    ├── fig1_trajectory.png          ENU 轨迹（按时间着色）+ 起点/终点/目标
    ├── fig2_nav_timeseries.png      dist / v_ratio / 指令 / 状态 四联
    ├── fig3_state_timeline.png      a3d 状态 + a3d_e 模式 + estop 门控时间线
    ├── fig4_localmap_topview.png    最后一帧 localmap 俯视（按 z 着色）+ 轨迹
    ├── fig5_never_stop.png          v_ratio 分布 + 零速/完全静止区间
    └── screenshots/                 现场截图 5 张（来源见下节）
```

---

## 3. 截图与 bag 的对应关系（可核对）

截图是 `./view_bag.sh` 回放时的 rviz 窗口（点云按 `AxisColor` 着色、亮绿线是轨迹、
蓝色小圈是机器人 + FOV 环带）。哪张图对应哪条包，靠 `.ros_log/` 里
`rosbag2_storage: Opened database …` 的时间戳复原：

| 截图 | 抓取时间 | 当时 rviz 在放 | 说明 |
|---|---|---|---|
| [`shot_170505_bag2_163057.png`](figures/screenshots/shot_170505_bag2_163057.png) | 17:05:05 | `a3d_20261210_163057`（17:03:34 起播） | **bag2**，回放到约 91 s |
| [`shot_170556_bag1_145247.png`](figures/screenshots/shot_170556_bag1_145247.png) | 17:05:56 | `a3d_20261210_145247`（17:05:24 起播） | **bag1**，回放到约 32 s |
| [`shot_170606_bag1_145247.png`](figures/screenshots/shot_170606_bag1_145247.png) | 17:06:06 | `a3d_20261210_145247`（同上） | **bag1**，回放到约 42 s |
| `shot_120623_bag_20261209_173157.png` | 12:06:23 | `a3d_20261209_173157`（12:04:17 起播） | 来源包**已删除**，只作地形外观参考 |
| `shot_120917_bag_20261209_172649.png` | 12:09:17 | `a3d_20261209_172649`（12:06:50 起播） | 同上 |

> 12:06 / 12:09 两张是上午回放 12-09 的包时截的，那两条包没留下，
> 所以它们**不具备可复现性**，只作为「同一场景地形的样子」参考。
> 想复现形状请看 `fig4_localmap_topview.png`（同一批数据的严格俯视图）。

---

## 4. 指标总表（脚本生成）

完整 28 行表格见 [`data/summary.md`](data/summary.md)，这里是关键几行：

| 项 | bag1 (14:52) | bag2 (16:30) |
|---|---|---|
| 路径长度（剔除跳变） | 23.0 m | 32.4 m |
| 净位移 | 13.9 m | 8.2 m |
| 平均速度 | 0.103 m/s | 0.187 m/s |
| 距目标 起 → 最小 → 末 | 31.0 → 18.7 → 18.7 m | 39.8 → 31.8 → 31.8 m |
| `v_ratio` 均值 / p05 | 0.46 / 0.21 | 0.46 / 0.25 |
| 指令 v>0 占比 | 48.4 % | 72.7 % |
| **最长完全静止段** | **0.7 s** | **12.8 s**（全部落在急停门控 102.4–115.1 s 内） |
| a3d 状态 | NAVIGATE 78 % / SCAN 22 % | NAVIGATE 86 % / SCAN 14 % |
| a3d_e 模式 | ESCAPE 57 % / NAVIGATE 43 % | ESCAPE 51 % / NAVIGATE 49 % |
| 地图点数 首 → 峰 | 2 853 → 8 306 | 6 229 → 8 491 |
| localmap 覆盖 x / y | [-21.2, 7.9] / [-10.9, 8.2] m | [-16.1, 7.4] / [-7.7, 9.7] m |
| 主循环 `fr1_hz` | 10.11 Hz | 8.62 Hz |

---

## 5. 复现（板上就能跑，不需要雷达、不动车）

```bash
source /opt/ros/humble/setup.bash            # export_csv 要 rclpy 反序列化
cd <repo>/experiments/2026-12-10_bench_v3

python3 analysis/export_csv.py ../../../bags data/csv     # 18 s，出 32 个 CSV
python3 analysis/summarize.py                            # 纯统计，出 summary.json/md
python3 analysis/make_figures.py                         # 出 5 张图（fig4 要读 bag 点云）
```

看某个包的原始点云/轨迹，用仓库自带的回放脚本：

```bash
./view_bag.sh 20261210_163057          # 3D 可拖拽
./view_bag.sh --2d 20261210_145247     # 俯视
```

---

## 6. 一句话结论

两条包**都证明「不停车」策略生效**（非急停时段最长完全静止 0.7 s），地图也稳定
（0.15 m 栅格、8 千余单元、10 Hz 输出）；但两条都**没到目标点**：`dist` 分别停在
18.7 m / 31.8 m，期间 a3d_e 有一半以上时间在 ESCAPE（用「减速 + 加大角速度」换空间）。
bag2 还暴露两个新问题：odom→ENU 帧旋转自动标定完成时**位置重锚跳了 3.5 m 并重配准目标**，
以及后半段 **yaw 毛刺被 ENU 关口反复拒收**（±36–52°/0.1 s）。详见
[`ANALYSIS.md`](ANALYSIS.md)。
