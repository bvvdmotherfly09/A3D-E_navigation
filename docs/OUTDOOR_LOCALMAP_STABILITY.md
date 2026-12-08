# 室外稀疏几何场景下的局部地图稳定性

## ——里程计 2.5D 栅格与 FAST-LIO2 的受控仿真对照

> 技术报告 / 论文草稿　|　2026-12-08　|　分支 `feat/enu-b2`
>
> 代码：同一份 A3D/A3D-E，`source=localmap_v15|fastlio_m2`；实验开关与失败分析见
> [README §0](../README.md) 和 [COMPARE_RESULTS.md](COMPARE_RESULTS.md)。
> 原始数据：`runs/paper_compare/`（体积大，gitignore）；汇总表：
> [paper/metrics.csv](paper/metrics.csv)；图：`docs/paper/`。
>
> **结论先行**：在本组仿真中，室外“几何单调/稀疏”场景确实会让 FAST-LIO2 的
> x/y 出现米级到百米级漂移，而基于 `/odom`+IMU 的 2.5D 局部图在同一场景下
> 更稳定；但 V2 的失败并非全部由 SLAM 漂移解释，3D→2.5D 的场表达和 A3D-E
> 的局部极小同样重要。因此工程结论是“退化场景回退/混合”，不是“全面否定 LIO”。

---

## 摘要

室外平坦、少纹理、少垂直结构的场景对激光惯性里程计并不友好：FAST-LIO2 的
点云匹配约束不足，位姿可能仍然连续输出，但相对真值持续偏离，形成“静默漂移”。
本文用**同一个 A3D-E 规划器、同一套仿真条件**，对两种局部图/里程计做受控对照：

- **S15**：`/odom` twist + IMU 航向 + 0.15 m 2.5D 高程栅格，15 m 半径 / 10 m 行程窗，
  `icp_mode=none`；
- **S2**：FAST-LIO2 iEKF + 15 m 3D M1 → 0.2 m 2.5D M2 + ENU（1 Hz 门控 GNSS）。

实验覆盖 6 类世界：**无特征平地（新增 30 m 压力测试）**、散布岩石平地、坡面绕行、
凹形脊线、窄门 S 弯和陷阱；固定 1 m GNSS、1 m 到达、16 Hz、scan off、P1 off，
只改变 `source`。除成功率外，同时记录 **raw LIO 相对真值的漂移**、A3D 位姿误差、
地图点数、有效路径数和 ENU 健康状态。

主要结果：

1. **无特征平地**上 S2 的 raw LIO 最大漂移 **30.1–30.7 m**（RMSE 17.1–17.6 m），
   而 S15 的 A3D 最大误差 **0.12–0.14 m**；S2 仍能到达，是因为 ENU 全局层把
   A3D 位姿拉了回来，**任务成功不等于 SLAM 健康**。
2. **散布岩石平地**上 LIO 最大漂移为 **0.15–2.1 m**，两套都 5/5 到达；
   虽有个别 seed 到 2 m，但比无特征平地的 30 m 低一个量级，说明 FAST-LIO2
   并非“总是漂”，而是依赖几何可观性。
3. **坡面/凹腔**上 S2 的 LIO 连续漂移达到 **8–129 m**（坡面另有 757 m 与
   3.5×10⁴ m 的发散/数值爆掉），A3D 误差 1.6–3.8 m，规划成功率明显低于 S15；
   凹腔上 S2 为 **0/3**，S15 为 **2/3 规划到达**。
4. **窄门 S 弯**出现反例：S2 的 LIO 只有 0.1–0.2 m 漂移，但仍有一次 3.44 m
   停住；说明 V2 的失败还有场表达/A3D-E 层的原因，不能全部归因于 SLAM。
5. 因此，在室外稀疏场景的**局部规划**中，里程计 2.5D 栅格是更稳定、更便宜的
   默认选择；FAST-LIO2 适合几何丰富/需要 3D 的场景，退化时应切回
   `M2_fb`（M1 + V1.5 位姿）或直接走 2.5D odom 源。

**关键词**：2.5D 局部地图；FAST-LIO2；几何退化；里程计；A3D-E；室外导航

---

## 1. 引言

### 1.1 背景

V1.5 的 A3D-E 使用 `/odom` twist + IMU 航向 + 2.5D `LocalMap`：每帧点云经重力
水平化后，按里程计位姿写入 0.15 m 高程栅格，15 m 半径 / 10 m 行程窗裁剪，
`icp_mode=none`。它不建全局图、不做回环，也不做 scan matching；稳定版的
4 世界 × 3 seeds 达到 12/12（A3D 基线 2/4）。

V2 用 FAST-LIO2 iEKF 替换混合里程计，用 15 m 3D M1 替换 2.5D `LocalMap`；
后续又加 ENU（1 Hz 门控 GNSS）与 M2（M1→0.2 m 2.5D 地面），希望提高
坡面/凹腔的定位与局部图质量。实际结果却是：平地和短任务可用，**凹腔 0/3**，
坡面也出现停住；而同一 A3D-E 在 S15 上仍有 2/3 规划到达。

### 1.2 研究问题与假设

本文要回答的不是“FAST-LIO2 好不好”，而是一个更窄、更可证伪的问题：

> **在室外几何单调/稀疏的场景里，FAST-LIO2 作为 localmap 核心，是否比
> 基于里程计的 2.5D 栅格更不稳定？如果是，失效发生在哪一层？**

对应三个假设：

- **H1（退化）**：几何特征越少，FAST-LIO2 的 x/y 可观性越差，raw LIO 相对
  真值的漂移越大；
- **H2（局部图）**：在同一 A3D-E 下，S15 的 2.5D odom 图比 S2 的
  FAST-LIO2+M2+ENU 更稳定，表现为更小的 A3D 误差和更高的到达率；
- **H3（多因）**：V2 的失败不全是 SLAM 漂移；3D M1 的垂直结构、M2 的场表达、
  A3D-E 的局部极小也会独立造成失败。

### 1.3 贡献

1. 一个**同 A3D-E、同条件**的 S15/S2 受控对照，覆盖 6 类世界，明确区分
   “raw LIO 漂移”“ENU 后的 A3D 误差”“任务成功率”三个层次；
2. 新增**无特征平地 30 m**压力测试，给出 FAST-LIO2 “静默漂移”的直接证据：
   LIO 停在原点附近，真值已走 30 m，但任务仍能到达；
3. 给出 V2 失效时的**关键数据与截图**：LIO 漂移曲线、有效路径数/地图点数、
   M1 vs M2 关键帧、A3D 场塌缩；
4. 一个反例（窄门 S 弯）说明“SLAM 漂移”不是 V2 失败的唯一原因，避免过度归因。

---

## 2. 系统与两种局部图

### 2.1 共同的 A3D/A3D-E

两套源共用同一份 `a3d_e_node`、同一套 A3D/A3D-E 参数。`source` 只提供：

- `pose = (x, y, z, yaw)`；
- 重力对齐的世界系点云。

A3D 的 SS-Map（N=24）、DBSCAN、SVD 坡度、TFSI/TFSH/TFSF、sigmoid λ、
力 `F_R/θ_R/v_R` 以及 A3D-E 的 D1–D4、SA 选点、虚拟点、侧向链、L1/L2/restart
完全一致。因此两套的差异只能来自 **localmap + 里程计**（以及 S2 的 ENU/GNSS）。

### 2.2 S15：里程计 + 2.5D 栅格

- 位姿：`/odom` twist 积分（`use_odom_twist=true`）+ IMU 航向；`z` 固定 0；
- 点云：TF 到 `base_link`，IMU 重力水平化，裁 0.5–13 m；
- 地图：0.15 m 栅格，15 m 半径、10 m 行程窗；每个格子只存**最新高度**
  （`replace`，不是平均）；每 5 帧裁剪；
- 局部图：抽取 6–8 m 面点回车体系，交给 A3D；
- `icp_mode=none`：不做高度 ICP/scan matching，帧间一致性完全由 odom+IMU 决定；
- 无回环、无全局优化；漂移被 15 m/10 m 局部窗限制在局部。

### 2.3 S2：FAST-LIO2 + M1→M2 + ENU

- FAST-LIO2 iEKF，15 m 球 3D 点云 M1（0.2 m 体素）；
- `surface_builder` 把 M1 压成 0.2 m 2.5D M2（min-z、去尖刺、2×中值、连通域）；
- `enu_bridge` 用 LIO 帧间增量做预测、1 Hz 门控 GNSS 做位置观测，
  输出 `TF enu→map`、`/odom_enu`、`/enu/local_map`；
- A3D 在 ENU 下规划，消费 M2；
- ZUPT：原地转/静止时冻结 LIO 平移；P1 复位关闭；scan off。

### 2.4 关键差异

| 维度 | S15 | S2 |
| --- | --- | --- |
| 位姿来源 | `/odom` twist + IMU | FAST-LIO2 iEKF |
| 局部图 | 0.15 m 2.5D 高程 | 15 m 3D M1 → 0.2 m 2.5D M2 |
| 帧间对齐 | odom+IMU，无 ICP | iEKF 点云匹配 |
| 全局层 | 无（odom 系） | ENU + 1 Hz GNSS |
| 失败模式 | odom 漂移/打滑 | LIO 退化、3D 墙、ENU 重锚 |
| 计算开销 | 低（无 LIO/M2） | 高（LIO+ENU+M2） |

---

## 3. 实验设计

### 3.1 固定条件

| 项 | 值 |
| --- | --- |
| GNSS | 1.0 m（URDF 9×10⁻⁶°，`gnss_sigma=1.0`） |
| 到达 | `goal_tolerance=1.0 m`（两套共用） |
| 控制 | `drive_mode=angle`，`control_mode=direct`，`v_max=0.28`，16 Hz |
| 扫描/任务层 | `scan_enabled=false`，`goal_router=false`，`LIO_RESET_ENABLE=false` |
| 真值 | `/odom_true` 只记录，不进入算法 |
| 运行 | 8 核 / 4.3 GB VM，headless，一次一个实例 |

### 3.2 世界与重复

| 世界 | 尺寸/任务 | 几何特征 | 重复（每源） |
| --- | --- | --- | --- |
| `flat` | 30 m 直线，无岩石 | **无特征**，仅地面 | 3 |
| `obst_field` | 14 m，7 块岩石 | 丰富但稀疏 | 5 |
| `a3d_course` | 22 m，偏置陡丘 | 坡面 + 少量垂直结构 | 4 |
| `concave` | 26 m，U 形脊线 | 凹腔 + 垂直墙面 | 3 |
| `obst_slalom3` | 16 m，三块挡板 | 窄门 + 转角 | 2 |
| `trap` | 22 m，正对陡丘 | 局部极小 | 1 |

`flat` 是本文新增的压力测试：200 m × 200 m 平地、无岩石/墙体，目标 (30,0)；
它把“几何单调”推到极限。`obst_field` 是对照：同样是平地，但有 7 块岩石，
LIO 有足够的几何约束。

### 3.3 指标

- **规划到达**：终端 `ARRIVED` 且规划系 `dist<=1.0 m`；
- **真值到达**：真值终点距目标 `<=1.0 m`；两者同时为 `mission_success`；
- **A3D 误差**：`run.csv` 的规划位姿对真值插值，报告 RMSE / max / final；
- **raw LIO 漂移**：`truth.csv` 的 `src=lio` 对 `src=true` 插值，
  报告 RMSE / max / final；这是 ENU 之前的 LIO 本体误差；
- **地图健康**：`map_points`、有效路径数（`h>0` 的扇区数）、`hmax`、
  `/a3d/status` 的 `cells`；
- **事件**：`No Effective Points!`、`LIO jump rejected`、`GNSS re-anchor`、
  `DEGRADED`、`speed gate`、`freeze`。

> raw LIO 与 A3D 误差必须分开看：ENU 可以把 A3D 的**全局位置**拉回，
> 但无法修复 LIO 的局部点云/M2。任务成功不代表局部图正确。

### 3.4 统计口径

每源的重复次数见上表；`flat` 3 次、`obst_field` 5 次、`course` 4 次、
`concave` 3 次、`slalom` 2 次、`trap` 1 次。样本量小，本文只做描述性统计，
不报告显著性检验；所有成功率都给精确计数，避免把 1/2 写成 50%。

---

## 4. 结果

| 世界 | S15 n | S15 规划 | S15 真值 | S2 n | S2 规划 | S2 真值 | S15 A3D max [m] | S2 A3D max [m] | S2 LIO max [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 无特征平地 | 3 | 3 | 3 | 3 | 3 | 3 | 0.12–0.14 | 2.46–3.22 | 30.10–30.72 |
| 岩石场 | 5 | 5 | 5 | 5 | 5 | 5 | 0.01–0.12 | 0.48–2.31 | 0.15–2.13 |
| 坡面 | 4 | 4 | 4 | 4 | 1 | 1 | 0.05–0.22 | 1.62–3.78 | 39.12–90.22* |
| 窄门 S 弯 | 2 | 2 | 2 | 2 | 1 | 1 | 0.02–0.03 | 0.43–0.47 | 0.12–0.22 |
| 凹腔 | 3 | 2 | 1 | 3 | 0 | 0 | 0.14–0.30 | 2.65–3.20 | 8.43–128.97 |
| 陷阱 | 1 | 0 | 0 | 1 | 0 | 0 | 0.27 | 0.77 | 数值爆掉* |

> **表 1**：同条件 S15/S2 汇总；“S15/S2 规划/真值”是“规划到达/真值到达”的计数。
> `A3D max` 是规划位姿对真值的最大误差；`LIO max` 是 raw LIO（ENU 前）对真值的
> 最大误差。`*`：坡面 seed4 的 LIO 已到 757 m、seed5 为 3.5×10⁴ m，陷阱为
> 3.0×10⁴ m，均属发散/数值爆掉，不纳入 39–90 m 的连续漂移区间；详见附录 A。

### 4.1 几何稀疏性决定 LIO 漂移

![轨迹对照](paper/fig_trajectories.png)

**图 1**：同条件、同 seed 的规划轨迹。S15（蓝）在平地/坡面/凹腔都更平滑；
S2（橙）在 `flat` 上出现 ±0.8 m 的横向抖动，在 `course`/`concave` 上出现
大范围绕圈/回撤，最终停住。真值为灰色虚线。

![LIO 漂移](paper/fig_lio_drift.png)

**图 2**：raw LIO 与 A3D 的误差。上排是轨迹，下排是误差-时间。
左列 `flat`：raw LIO（红）几乎停在原点，真值已走到 30 m；A3D（橙）被 ENU
拉回，最终 0.48 m。右列 `concave`：LIO 在 100–250 s 反复漂到 10–15 m，
A3D 误差 2–3 m；S15（蓝）始终 <0.3 m 并最终到达。

`obst_field` 是反例：7 块岩石提供了基本的几何约束，S2 的 LIO 最大漂移为
0.15–2.1 m（个别 seed 到 2.1 m），两套都 5/5 到达。可见问题不是
“FAST-LIO2 不行”，而是**几何退化时不行**；有特征也不等于零漂移。

### 4.2 无特征平地：任务成功但 SLAM 静默失败

`flat` 的 S2 是本文最重要的案例：

- raw LIO 最大漂移 **30.1–30.7 m**，RMSE **17.1–17.6 m**，final 与 max 同量级；
- LIO 的 x/y 基本停在原点（|x|<0.7 m），而真值走到 (30,0)；
- A3D 依赖 ENU/GNSS，最大误差 **2.46–3.22 m**，final 0.21–0.48 m，仍 `ARRIVED`；
- 每个 seed 的 ENU 记录约 430 个 `REANCHOR` 帧、9 次 `LIO jump rejected`；
- S15 的 A3D 最大误差 **0.12–0.14 m**，轨迹几乎是直线。

这说明 FAST-LIO2 在无特征平地上不是“报错退出”，而是**输出一个看似连续、
实际不随车移动的位姿**；如果没有 ENU，A3D 会以为车没走。任务层的成功
掩盖了局部图的错误——在坡面/凹腔，这种错误会直接变成停住。

### 4.3 坡面与凹腔：LIO 漂移 + 场表达叠加

`a3d_course`（坡面）：

- S15 **4/4** 规划到达，A3D max 0.05–0.22 m；
- S2 **1/4** 规划到达：seed2 到达 0.73 m；seed1 在 8.36 m `STALLED`，
  seed4 在 2.31 m `LOW_FORCE`，seed5 在 12.32 m `LOW_FORCE`；
- seed1/2 的连续 LIO 漂移 39.1/90.2 m；seed4 到 757 m（已发散），
  seed5 到 3.5×10⁴ m（数值爆掉，单步 398 m/0.1 s）；
- ENU 在 seed1 记录 1144 个 `DEGRADED`、383 个 `REANCHOR`；
  seed4 记录 4013 个 `DEGRADED`、150 个 `REANCHOR`。

`concave`（凹形脊线）：

- S15 **2/3 规划到达**（1/3 严格真值；s1 真值 1.013 m），A3D max 0.14–0.30 m；
- S2 **0/3**，LIO 最大漂移 8.4/14.7/129.0 m，A3D max 2.6–3.2 m；
- s1 的 `cells=0/144` 出现在 98.1 s，`hmax=0`，但地图仍有 4k–12k 点；
  也就是说**不是没有点云，而是 A3D 的 1 m cell 把所有 path 判成不可通行**；
- s2 的 LIO 漂到 129 m，ENU 记录 3045 个 `DEGRADED`、890 个 `REANCHOR`；
- 两组最终都 `STALLED`/`LOW_FORCE`。

![凹腔失败时间线](paper/fig_failure_timeline.png)

**图 3**：concave S2 seed1 的失败时间线。上：raw LIO 从 0.3 m 漂到 14.7 m，
A3D 被 ENU 限制在 2–3 m；下：有效路径数在 98.1 s 首次降到 0，之后反复
塌缩/恢复，最终在 268 s 停住；地图点数并没有归零。

### 4.4 关键帧：M1 的垂直结构与 M2 的单值面

![M1 vs M2](keyframe_m1m2.png)

**图 4**：V2.1/M2 的失败关键帧（专用 keyframe run，`runs/keyframe/concave/a3de_kf`；
不是统一 A/B 的 seed，只用于机制说明）。M1 保留墙面/台阶的垂直结构；
M2 把它压成单值 2.5D 地面。A3D 的 1 m × 0.57 m cell 在 M1 上会同时拟合
地面和墙面，SVD 平面被拉出假坡度，`ti=0` 从第一个坏 cell 起截断整条 path。

![A3D 场塌缩](keyframe_a3d.png)

**图 5**：同一关键帧的 A3D 输出。h 只剩 3/24 个扇区非零，hmax=0.67；
TFSH/TFSI 热力图出现大面积 0。此时 M1 仍有 29k 点、M2 6.8k 点，
所以问题是**场表达**，不是“图空了”。

![南坡 LIO 跳变](south_3d_env.png)

**图 6**：南坡的 LIO 原始轨迹相对真值跳了 26.6 m；M1/M2 仍按错误位姿发布。
这是 FAST-LIO2 在少垂直结构、25–45° 坡面上的典型退化。

### 4.5 反例：窄门 S 弯不是 SLAM 的锅

`obst_slalom3`：

- S2 的 raw LIO 最大漂移只有 0.12–0.22 m，`DEGRADED/REANCHOR` 均为 0；
- 但 seed2 仍在 3.44 m 停住（`STALLED`），S2 只有 1/2 到达；
- S15 2/2 到达，A3D max 0.02–0.03 m。

这说明 V2 的失败至少有两类：

1. **LIO 退化型**：flat/course/concave，raw LIO 先漂，M2/A3D 跟着错；
2. **场表达/局部极小型**：slalom seed2，LIO 很好但 A3D 仍在窄门/挡板处停住。

因此不能把 S2 的所有失败都写成“SLAM 漂移”；本文的 H3 成立。

### 4.6 陷阱：LIO 数值爆掉

`trap` 的 S2 记录到 **1860 帧 `No Effective Points`**、raw LIO 坐标达到
**3.0×10⁴ m**、单步 **36.8 m/0.1 s**，属于数值爆掉/跳变，不是连续漂移；
因此本文的漂移统计不包含这一组。
两套在 trap 都 0/1，且 V1.5 完整栈在 trap 曾 3/3（scan on、0.5 m），
说明 trap 对 scan/参数/预算敏感，不是本文主结论。

---

## 5. 失效机制

### 5.1 为什么无特征平地会让 FAST-LIO2 静默漂移

FAST-LIO2 的 x/y 由 LiDAR 点云匹配 + IMU 预测约束。平坦、无岩石、无墙体的
场景中，点云在水平方向近似平移不变：ICP 的平移分量的代价面很平，
iEKF 的 x/y 更新接近零。结果不是崩溃，而是：

- LIO 仍以 10 Hz 输出位姿；
- 位姿在原点附近小幅抖动；
- 相对真值的误差随真实位移线性增长（本文 30 m/120 s）。

这类“静默漂移”比直接报错更危险，因为下游 A3D 无法从位姿本身看出问题。

### 5.2 3D M1 的垂直结构如何破坏 A3D

A3D 的每个 cell 是 1 m × 0.57 m 的平面拟合。M1 的一个 cell 里可能同时有
地面、墙面、屋檐；SVD 会把这些点拟合出一个倾斜/高方差的平面，
`max_cell_height_range=0.45 m` 和 flatness 门控把该 cell 判成不可通行。
由于 path 从第一个坏 cell 起截断，**一个坏 cell 就能让整条 path 消失**。

M2 的 min-z/中值/连通域把墙面压成 2.5D 单值面，修复了“有图但 h=0”的输入层；
但 M2 仍然使用 LIO 的 `T_enu_map`，LIO 漂移时 M2 的几何跟着漂，
所以 M2 不能修复 5.1。

### 5.3 ENU 能救全局位置，但救不了局部图

ENU 的 1 Hz GNSS 观测可以把 A3D 的全局 `(E,N)` 拉回，因此 `flat` 上 S2
仍能到达；但：

- ENU 只改 `T_enu_map`，不修复 M1/M2 的点云；
- 凹腔/坡面上 LIO 漂移大，GNSS 新息被卡方门控拒绝，10 s 后才重锚；
- 重锚后 A3D 的位置跳变、M2 与位姿错位，A3D-E 的逃逸相位也被打乱。

本文的 `DEGRADED/REANCHOR` 计数（course 1144/383，concave 3045/890）
就是这一层的直接证据。

### 5.4 为什么 2.5D odom 图更稳

S15 的优点不是“更准的 SLAM”，而是**不把问题交给一个可能退化的匹配器**：

- 位姿由 odom+IMU 给出；短程内轮式里程计误差小；
- 2.5D 单值面天然把垂直结构压成高度跳变，A3D 的 cell 不会同时拟合墙和地；
- 局部窗口 15 m/10 m，漂移被限制，不会出现 100 m 级假平移；
- 没有 ICP 反馈回路，不会因错误匹配把图拉飞。

代价是：它依赖 odom，不能建全局图，也没有回环；长距离/打滑场景会漂。
V1.5 的 12/12 还是 `/odom_true` 的位姿上界；当前 S15 用 `/odom` 仍 2/3，
说明在仿真短程里 odom 的误差远小于 LIO 的退化误差。

### 5.5 适用边界

- **几何丰富**（岩石/墙/台阶）：FAST-LIO2 明显更好（field 0.15–2.1 m，5/5），
  应优先用 S2；
- **几何稀疏/平坦/长坡**：S15 更稳；若必须用 LIO，应加退化检测与回退；
- **窄门/局部极小**：两套都可能停，需要 A3D-E/场表达层单独修，不是换 localmap 能解决；
- **长距离/现场**：建议 P2 的 `M2_fb`（M1 点云 + V1.5 位姿）做退化回退，
  不要直接复用已含退化 LIO 变换的 M2。

---

## 6. 讨论与局限

### 6.1 与“V2 全面优于 V1.5”的关系

本文不支持“V2 全面优于 V1.5”，也不支持“FAST-LIO2 不适合室外”。更准确的
表述是：

> FAST-LIO2 在几何可观时明显更强；在室外稀疏/退化场景，LIO 的静默漂移会
> 通过 M2/ENU 传入规划；此时 2.5D odom 图是更稳定的局部图基线。

### 6.2 局限

1. **仿真**：Gazebo 平地/坡面比真实室外更“干净”；没有真实纹理、植被、
   动态物体、轮式打滑。`flat` 是无特征极限测试，不代表所有室外平地。
2. **里程计理想**：S15 的 `/odom` 由履带指令积分，仿真中误差小；真实履带
   打滑会让 S15 变差。V1.5 12/12 还使用了 `/odom_true`。
3. **样本量**：每源 1–5 次；只做描述性统计，不做显著性检验。
4. **GNSS 1 m + ENU**：S2 的任务成功率被 ENU 抬高；raw LIO 漂移与任务成功
   必须分开看。5 m GNSS 下结论可能更偏向 S15。
5. **LIO 漂移度量**：`truth.csv` 的 `src=lio` 是 raw LIO（ENU 前）；不同 run 的
   LIO 输出频率/跳变会影响 max；trap 的数值爆掉已排除。
6. **M2/关键帧**：图 4–6 来自 V2.1/M2 的专用 keyframe run，不是统一 A/B 的
   每一个 seed；用于机制说明，不用于统计。
7. **单机/单版本**：未做多机器、多地图、多参数敏感性；主实验用 `icp_mode=none`，
   附加测试的 `icp_mode=z` 会发散（README §0.5），未纳入本文统计。

### 6.3 对工程实践的建议

1. 平地/短程：S2 可用，但监控 raw LIO 与 ENU 的残差；任务成功不等于局部图正确；
2. 坡面/凹腔/长距离：默认 S15，或 P2 `M2_fb`；不要在退化时复用 M2；
3. 窄门/局部极小：先修 A3D-E 的 wall-follow/restart 预算，不要先换 localmap；
4. 现场 2 km：先做 LIO 退化检测 + 原子回退，再谈全局建图/回环。

---

## 7. 结论

在本组受控仿真中：

- 室外无特征平地会让 FAST-LIO2 产生 **30 m 级静默漂移**；任务层被 ENU 救回，
  但局部图已经错了；
- 几何丰富的岩石场，LIO 漂移 0.15–2.1 m，两套都 5/5 稳定到达；
- 坡面/凹腔，S2 的 LIO 连续漂移 8–129 m（另有 757 m/数值爆掉），A3D 成功率明显低于 S15；
- 但窄门 S 弯的反例说明 V2 的失败还有场表达/A3D-E 层原因，不能全部归因于 SLAM。

因此，**“室外稀疏场景下，基于里程计的 2.5D 局部图比 FAST-LIO2 更稳定实用”**
这一观点在本文的仿真范围内成立，但应表述为“局部图/退化场景的工程选择”，
而不是“FAST-LIO2 无价值”。下一步是把 `M2_fb` 回退做成在线、原子切换，
并在 2 km 现场验证。

---

## 参考资料

1. W. Xu, F. Zhang. *FAST-LIO2: Fast Direct LiDAR-Inertial Odometry*.
   IEEE Transactions on Robotics, 2022.
2. `hku-mars/FAST_LIO`（FAST-LIO2 上游）与 `Ericsii/FAST_LIO_ROS2`（ROS 2 移植）；
   本仓库 vendored 版本见 `src/fast_lio/`。
3. 本仓库内部文档：[A3DE_FASTLIO_MIGRATION.md](A3DE_FASTLIO_MIGRATION.md)、
   [ENU_B2.md](ENU_B2.md)、[M2_LOCAL_SURFACE.md](M2_LOCAL_SURFACE.md)、
   [V2_CONCAVE_FAILURE.md](V2_CONCAVE_FAILURE.md)、[COMPARE_RESULTS.md](COMPARE_RESULTS.md)。

---

## 8. 复现

### 8.1 数据与脚本

| 文件 | 作用 |
| --- | --- |
| `runs/compare/run_compare.sh` | 统一 runner；`source=v15` 或 `v2`，`ICP_MODE=none`/`z`/`4dof` |
| `runs/compare/analyze_paper.py` | 生成 `docs/paper/metrics.csv` |
| `runs/compare/make_paper_figs.py` | 生成图 1–3、成功率图 |
| `docs/paper/metrics.csv` | 逐 run 指标（已跟踪） |
| `docs/paper/fig_*.png` | 论文图（已跟踪） |
| `runs/paper_compare/` | 原始 run（体积大，本地/gitignore） |

### 8.2 命令

```bash
# 无特征平地（30 m）
OUT_BASE=$PWD/runs/paper_compare \
  ./runs/compare/run_compare.sh v15 flat 180 flat_s1 1 auto 30 0
OUT_BASE=$PWD/runs/paper_compare \
  ./runs/compare/run_compare.sh v2  flat 240 flat_s1 1 auto 30 0

# 凹腔
OUT_BASE=$PWD/runs/paper_compare \
  ./runs/compare/run_compare.sh v15 concave 900 s1 1 auto 26 0
OUT_BASE=$PWD/runs/paper_compare \
  ./runs/compare/run_compare.sh v2  concave 900 s1 1 auto 26 0

# 指标与图
python3 runs/compare/analyze_paper.py \
  --root runs/paper_compare --out docs/paper/metrics.csv
python3 runs/compare/make_paper_figs.py \
  --root runs/paper_compare --out docs/paper
```

### 8.3 数据说明

- `run.csv`：A3D 每帧 `t,x,y,yaw,dist,theta,v_ratio,v,state,map_points,h0..h23`；
- `truth.csv`：`stamp,src,x,y,z,yaw`，`src=true|lio`；
- `enu.csv`：ENU EKF 状态、GNSS 残差、`health`；
- `console.log`：`cells=...`、`No Effective Points!`、`LIO jump rejected`、
  `GNSS re-anchor` 等事件；
- `escape.csv`：A3D-E 状态机。

> 原始 run 约 70 MB，未入库；`docs/paper/metrics.csv` 与图已入库，命令可复现。
> 由于仿真/机器负载，重复运行的时间会不同；成功率与 LIO 漂移结论比绝对时间更重要。

---

## 附录 A：逐 run 关键数据

| 世界 | tag | 源 | 终端 | 规划距 | 真值距 | A3D max | LIO max | map 点 | 有效路径 | 事件（jump/reanchor/degraded） |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| flat | flat_s1 | localmap_v15 | ARRIVED | 0.833 | 0.812 | 0.144 | nan | 7230 | 24 | 0/0/0 |
| flat | flat_s1 | fastlio_m2 | ARRIVED | 0.962 | 0.483 | 2.458 | 30.102 | 4013 | 18 | 0/428/0 |
| obst_field | s1 | localmap_v15 | ARRIVED | 0.983 | 0.95 | 0.013 | nan | 6784 | 18 | 0/0/0 |
| obst_field | s1 | fastlio_m2 | ARRIVED | 0.95 | 0.653 | 0.571 | 0.205 | 10891 | 24 | 0/0/0 |
| obst_field | field_s4 | fastlio_m2 | ARRIVED | 0.208 | 0.197 | 2.309 | 2.134 | 13138 | 24 | 0/50/0 |
| a3d_course | s1 | localmap_v15 | ARRIVED | 0.926 | 0.96 | 0.053 | nan | 7289 | 24 | 0/0/0 |
| a3d_course | s1 | fastlio_m2 | STALLED | 8.355 | 8.413 | 3.782 | 90.219 | 12170 | 24 | 0/1144/383 |
| a3d_course | s2 | fastlio_m2 | ARRIVED | 0.732 | 0.101 | 1.617 | 39.122 | 12811 | 24 | 0/100/414 |
| a3d_course | course_s4 | fastlio_m2 | LOW_FORCE | 2.311 | 1.744 | 3.192 | 757.168 | 14521 | 0 | 0/150/4013 |
| a3d_course | course_s5 | fastlio_m2 | LOW_FORCE | 12.323 | 10.699 | 1.765 | 34821.915 | 8789 | 0 | 0/200/4089 |
| concave | s1 | localmap_v15 | ARRIVED | 0.886 | 1.013 | 0.138 | nan | 7869 | 23 | 0/0/0 |
| concave | s1 | fastlio_m2 | LOW_FORCE | 10.567 | 10.433 | 2.648 | 14.699 | 4848 | 0 | 0/450/580 |
| concave | s2 | fastlio_m2 | STALLED | 13.731 | 13.893 | 2.984 | 128.974 | 11494 | 20 | 0/890/3045 |
| concave | s3 | fastlio_m2 | STALLED | 10.916 | 11.068 | 3.198 | 8.427 | 3956 | 0 | 0/100/444 |
| obst_slalom3 | s2 | fastlio_m2 | STALLED | 3.442 | 3.34 | 0.433 | 0.222 | 11068 | 21 | 0/0/0 |
| trap | s7 | fastlio_m2 | LOW_FORCE | 18.151 | 18.512 | 0.768 | 29874.688 | 7574 | 0 | 0/0/2550 |

> 完整表见 [paper/metrics.csv](paper/metrics.csv)（36 个完成 run）。
> `nan` 表示 S15 没有 `/lio/odometry`；`events` 为 `LIO jump rejected / ENU REANCHOR /
> DEGRADED` 的帧/行计数。

## 附录 B：失败日志摘录

```text
# concave S2 seed1（约 98 s）
cells=0/144  hmax=0.00  map=...  state=STALLED
# 不是地图空：map_points 仍在 4k–12k 量级

# course S2 seed1（约 150 s）
LIO 相对真值 4.15 m（150 s）→ 7.65 m（220 s）→ 27.3 m（400 s）
GNSS re-anchor after 10 rejects ...

# trap S2 seed7
raw LIO 坐标达到 2.1e4 m；单步 36.8 m/0.1 s
# 数值爆掉，已从漂移统计中排除
```

---

*报告结束。所有图由 `runs/compare/make_paper_figs.py` 生成；所有数字来自
`docs/paper/metrics.csv`，可追溯到 `runs/paper_compare/` 的原始 CSV。*
