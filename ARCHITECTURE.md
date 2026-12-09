# 仓库分支与版本架构

> 三分支模型：**HOSTCOMPUTER / SLAVECOMPUTER / INTEGRATION**
> 上位机当前交付：`v3.1-deploy-ready`（V3）
> 本文是仓库级导航；算法细节见 `README.md` 与 `docs/`。

---

## 1. 三条长期分支

| 分支 | 负责 | 主要内容 | 不在这里做 |
| --- | --- | --- | --- |
| **HOSTCOMPUTER** | 上位机 | ROS 2 / Gazebo 仿真、A3D / A3D-E、V1.5 主线、V2 并行源、V3、`a3de_deploy`、实验数据与论文文档 | STM32 固件、整车现场联调脚本 |
| **SLAVECOMPUTER** | 下位机 | STM32F4 固件、电机/履带驱动、UART `V/T` 协议、HEX 与板级文档 | ROS 节点、A3D 算法、PC 页面 |
| **INTEGRATION** | 整车集成 | 板端部署包、PC 网页/热点、现场实验归档、启动手册、集成交接书 | 算法版本开发、固件源码开发 |

三条分支是三个**长期存在的交付面**，不是三次提交。日常开发在
HOSTCOMPUTER 上完成算法，再把通过验收的 tag/提交合入 INTEGRATION；
SLAVECOMPUTER 只负责固件与串口协议。

### 1.1 旧分支合并去向

| 旧分支 | 原 tip | 去向 | 说明 |
| --- | --- | --- | --- |
| `main` | `88156ca` | **INTEGRATION** | 仅仓库初始提交；作为 merge parent 保留 |
| `Host_Computer` | `d2cca09` | **HOSTCOMPUTER** | V2 之后的统一源码，已是 V3 的祖先 |
| `Host_Computer_fastlio` | `b2010f7` | **HOSTCOMPUTER** | V2 FAST-LIO 线，tag `v2.0-deploy-ready` 仍可检出 |
| `feat/enu-b2` | `0b90f6a` | **HOSTCOMPUTER** | 重命名；tag `v3.1-deploy-ready` |
| `Slave_Computer` | `f3a7528` | **SLAVECOMPUTER** | 重命名，内容不变 |
| `integration` | `84e430b` | **INTEGRATION** | 文件级已被 `integration-final` 包含；吸收为 merge parent |
| `integration-final` | `4b18851` | **INTEGRATION** | 当前 INTEGRATION 的基线树 |
| `test` | `5ce67c9` | **INTEGRATION** | 旧 `a3d_bringup`/Nav2 实验；吸收为 merge parent |

合并后，旧 tip 仍可从新分支到达：

- HOSTCOMPUTER 的祖先链包含 `Host_Computer_fastlio`、`Host_Computer`、
  `feat/enu-b2` 的全部提交；
- INTEGRATION 的三个 merge commit（`7a718c6` / `53e103a` / `22989fa`）分别把
  `integration`、`test`、`main` 作为第二父提交，旧树可随时
  `git show <merge>^2:<path>` 取回；
- SLAVECOMPUTER 与 `Slave_Computer` 是同一棵树。

> `test` 上有 6 个 `src/a3d_bringup/` 文件（Nav2/SLAM 配置与
> `explore_return.py`）没有进入 `integration-final`。它们属于被淘汰的
> Nav2 尝试，保留在 `53e103a^2` 中，不在工作树里。

> **`main` 的临时状态**：GitHub 不允许删除当前默认分支。`main` 现在仅是
> 仓库默认分支，内容为初始 README；把默认分支切到 `INTEGRATION` 后，
> 执行 `git push origin --delete main` 即可完成“只保留三条分支”。
> 在此之前 `main` 会作为第四条分支暂时存在。

---

## 2. HOSTCOMPUTER 版本树

**主线只有一条：V1.0 → V1.5。** V2 是从 V1.5 分出的并行尝试；V3 回到
V1.5 主线，继承它的 2.5D 局部图与里程计，再加 P0 航向和低频 GNSS ENU。

```text
V1.0  A3D-E 原型（11-09）
 └─ V1.1  多帧 2.5D 局部图（11 月初，感知层）
     └─ V1.2  真值里程计 / 10 m SSLAM / 侧向链（11-15）
         ├─ V1.2.1 / V1.2.2  D4、虚拟点、goal envelope 修正
         └─ V1.3  分级逃逸 + 自动出生高度（11-17）
             └─ V1.4  节点级 360° scan + 绕圈兜底（11-17）
                 └─ V1.5  参数键修复 + 转向增益 + 可复现编排（11-17）
                     │      ★ 主线算法基线；V1.5 之前的数据不可直接横比
                     ├─ V1.6  6 世界户外评测集（11-22，代码仍为 V1.5）
                     │
                     ├─ V2  并行尝试（11-30）
                     │   │  FAST-LIO2 iEKF + 15 m 3D M1
                     │   │  删除混合里程计与 2.5D LocalMap
                     │   ├─ V2.0-deploy-ready（12-02）
                     │   │    fr1/fr2、串口、preflight、correction cap
                     │   └─ V2.1 ENU B2 + M2（12-04 / 12-06）
                     │       1 Hz 门控 GNSS + [E,N,ψ] EKF；M1→2.5D 地面
                     │       └─ v2.1-deploy-ready（12-09，V2 线交付归档）
                     │
                     └─ V3  继承 V1.5（12-09）
                         │  V1.5 2.5D LocalMap + /odom + IMU
                         │  + P0 零偏补偿航向
                         │  + 低频 GNSS ENU（[E,N,ψ] EKF）
                         │  + 无 LIO、无 M1/M2
                         ├─ v3.0（12-09）
                         └─ v3.1-deploy-ready（12-09，a3de_deploy V3）
```

### 2.1 怎么读这棵树

1. **V1.0–V1.5 是主版本**。每一版都在前一版上改执行层/逃逸层，
   A3D-E 的算法主体（SS-Map、SVD 坡度、TFSI/TFSH/TFSF、λ、候选选优）
   在 V1.5 已定型。
2. **V1.6 不是新算法**，只是把 V1.5 代码放到 6 世界 × 2 任务 × 4 次的
   评测集上跑，用来给出 44/48 的统计结论。
3. **V2 是并行的尝试，不是 V1.5 的继任者**。它换掉了 V1.5 的定位与局部图：
   FAST-LIO2 iEKF → 15 m 3D `M1` → 0.2 m 2.5D `M2`，并加 ENU。
   V2 在平地/短程可用，但坡面/凹腔受 3D 图场表达和 LIO 退化影响。
4. **V3 继承的是 V1.5，不是 V2**。V3 保留 V1.5 的 `/odom` + IMU +
   0.15 m 2.5D `LocalMap`，只加两件事：
   - P0：ZARU + 零偏补偿的航向（`yaw_source=fused`）；
   - 低频 GNSS ENU：`[E,N,ψ]` EKF、1 Hz 门控更新，输出 `enu` 系位姿。
   不启动 FAST-LIO/M1/M2，也不使用 V2 的 3D 局部图。
5. **`v2.1-deploy-ready` 不是 V3 的父版本**。它是 V2 线的交付标签，同时
   打包了 `localmap_v15` 源，用来做同条件 A/B；V3 的算法血缘直接从
   V1.5 出发。
6. **git 提交图与算法血缘不是一回事**。为了让 A3D/A3D-E 只保留一份代码，
   V3 的提交在时间上接在 V2.1 交付之后；这是“统一代码基座”的打包顺序，
   不代表 V3 继承 V2 的定位栈。判断版本关系以本节为准。

### 2.2 版本对照

| 版本 | 定位输入 | 局部图 | 输出坐标 | 入口 | 状态 |
| --- | --- | --- | --- | --- | --- |
| **V1.5** | `/odom` twist + IMU yaw（+ 可选 z ICP） | 0.15 m 2.5D `LocalMap`，R=15 m | `odom` | `a3d_e_demo.launch.py` | 算法基线；历史 12/12 用 `/odom_true` |
| **V2** | FAST-LIO2 iEKF | 15 m 3D `M1` → 0.2 m 2.5D `M2` | `map` / `enu` | `a3d_compare.launch.py source:=fastlio_m2` | 并行尝试；冻结维护 |
| **V3** | V1.5 `/odom` + IMU + P0 | V1.5 同款 2.5D `LocalMap` | `enu`（`enu->odom->base_link`） | `a3de_robot.launch.py` / `source:=localmap_v15 localmap_frame:=enu` | 当前主交付 |

V3 与 V1.5 共用同一份 `a3d_nav`，差异由参数选择：

```text
source:=localmap_v15          # 两者共用
localmap_frame:=odom          # V1.5 原始行为
localmap_frame:=enu           # V3：LocalMap 仍建在 odom，位姿/世界转 ENU
yaw_source:=imu               # V1.5 原始行为
yaw_source:=fused             # V3：P0 零偏补偿
```

### 2.3 代码目录（HOSTCOMPUTER）

```text
ugv_tracked_sim/
├── ARCHITECTURE.md                 # 本文：三分支 + HOSTCOMPUTER 版本树
├── README.md                       # 算法、仿真、实验与使用说明
├── HANDOVER.md                     # 交接手册
├── build.sh / colcon_defaults.yaml
├── scripts/check_env.sh
├── docs/
│   ├── V3_GNSS_LOCALIZATION.md     # V3 设计、参数、测试矩阵、部署
│   ├── YAW_P0.md                   # P0 航向零偏补偿
│   ├── COMPARE_V15_V2.md           # V1.5 vs V2 同条件 A/B 设计
│   ├── COMPARE_RESULTS.md          # 统一 A/B 结果
│   ├── OUTDOOR_LOCALMAP_STABILITY.md  # 论文稿
│   ├── DELIVERY_V2.1.md            # V2.1 历史交付
│   └── ...
├── runs/compare/                   # 统一 runner、summary、failure 截图
└── src/
    ├── a3d_nav/                    # 一份 A3D/A3D-E，两套 source
    │   ├── a3d_nav/
    │   │   ├── a3d_core.py         # A3D：SS-Map/DBSCAN/SVD/TFSI-TFSH-TFSF/λ
    │   │   ├── a3d_e_core.py       # A3D-E：D1–D4、SA、虚拟点、侧链、L1/L2
    │   │   ├── a3d_e_node.py       # V3 节点入口
    │   │   ├── source_v15.py       # V1.5/V3：odom+IMU+2.5D+GNSS ENU
    │   │   ├── local_map_v15.py    # V1.5 2.5D LocalMap
    │   │   ├── yaw_fusion.py       # P0：ZARU + 零偏补偿
    │   │   ├── enu_kf.py           # [E,N,ψ] ENU EKF
    │   │   ├── enu_node.py         # V2 ENU bridge
    │   │   ├── surface*.py         # V2 M1→M2 2.5D 地面
    │   │   ├── lio_supervisor.py   # V2 LIO 复位看护
    │   │   └── ...
    │   ├── launch/                 # a3d_e_demo / a3d_compare
    │   ├── config/                 # a3d_e_params / surface_params
    │   └── test/
    ├── a3de_deploy/                # V3 实车部署层
    │   ├── a3de_deploy/odom.py     # a3de_odom：指令 + IMU → /odom
    │   ├── a3de_deploy/preflight.py
    │   ├── a3de_deploy/bench_turn.py
    │   └── launch/a3de_robot.launch.py
    ├── fast_lio/                   # V2 并行源（V3 不启动）
    ├── ugv_description/
    ├── ugv_gazebo/
    └── livox_mid360_sim/
```

### 2.4 tag 对照

| tag | 版本 | 用法 |
| --- | --- | --- |
| `v1.2.0` | V1.2 | 历史算法/论文复现 |
| `v1.5` | V1.5 | 主线算法基线 |
| `v2.0-deploy-ready` | V2.0 | V2 FAST-LIO 部署硬化 |
| `v2.1-deploy-ready` | V2.1 | V2 线交付；双源 A/B 归档 |
| `v3.0` | V3 算法 | V1.5 + P0 + GNSS ENU，无 LIO |
| `v3.1-deploy-ready` | V3 部署 | 当前上位机交付；`a3de_deploy` 替换 V2 |

---

## 3. 分支工作流

### 3.1 HOSTCOMPUTER

```bash
git switch HOSTCOMPUTER
git pull --ff-only

# 新功能从 HOSTCOMPUTER 切出
git switch -c feat/<topic>
# ... 开发、测试 ...
git switch HOSTCOMPUTER
git merge --no-ff feat/<topic>
```

- 算法改动先进 HOSTCOMPUTER；V2 源只做致命修复，不再加新功能。
- V3 是默认上位机线；V2 的 `fastlio_m2` 保留用于对照与平地场景。
- 发布新版本时打 tag，并把 tag/提交合入 INTEGRATION 做板端验收。

### 3.2 SLAVECOMPUTER

```bash
git switch SLAVECOMPUTER
git pull --ff-only
```

- 固件、UART 协议、HEX 与板级文档都在这条线。
- 改 `V/T` 协议时必须同步通知 HOSTCOMPUTER 的 `lower_bridge` 与
  INTEGRATION 的板端部署包。

### 3.3 INTEGRATION

```bash
git switch INTEGRATION
git pull --ff-only
# 从 HOSTCOMPUTER 合入验收过的版本
git merge --no-ff v3.1-deploy-ready
```

- 只做集成、部署、现场脚本与实验归档，不在 INTEGRATION 上开发算法。
- 板端部署包、PC 网页、热点、systemd/udev、现场数据都放这里。
- 现场问题先回到 HOSTCOMPUTER/SLAVECOMPUTER 修，再合入。

---

## 4. 核对命令

```bash
# 目标：只有三条长期分支
# 当前 main 仍是 GitHub 默认分支，暂留；切默认到 INTEGRATION 后删除：
#   git push origin --delete main
git ls-remote --heads origin

# 版本树/合并关系
git log --oneline --graph --decorate --all

# 旧分支是否仍可达（用历史 tip，避免依赖已删除的远端分支名）
git merge-base --is-ancestor 4b18851 INTEGRATION && echo OK   # integration-final
git merge-base --is-ancestor 5ce67c9 INTEGRATION && echo OK   # test
git merge-base --is-ancestor 88156ca INTEGRATION && echo OK   # main

# INTEGRATION 的工作树应等于 integration-final
git diff --stat 4b18851 INTEGRATION
```
