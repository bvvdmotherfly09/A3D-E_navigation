# A3DE × FAST-LIO2 架构迁移（V2，2026-11-30）

> 目标：删掉 A3D/A3D-E 侧全部混合里程计（轮式 `/odom` twist + IMU 航向 + 高度 ICP +
> GNSS 门控），把定位与局部点云图统一换成 **FAST-LIO2 紧耦合 iEKF**；FAST-LIO
> 不建全图，只维护**机器人 15 m 半径球内**的点云；A3D 只消费 LIO 位姿与局部图。
>
> **2026-12-01 调试状态**：纯 LIO 在平坦少特征世界会漂移；当前版本增加了可选的
> GNSS 目标校正 / iEKF 位置轻推，并关闭了纯旋转扫描。实际参数、结果与未完成项见
> **[A3DE_FASTLIO_HANDOVER.md](A3DE_FASTLIO_HANDOVER.md)**。
>
> **2026-12-04 ENU（B2）**：A3D/A3D-E 已切到 GNSS ENU 全局系。`enu_bridge` 以
> FAST-LIO 帧间增量做预测、低频门控 GNSS 做观测，输出 `TF enu→map`、
> `/odom_enu`、`/enu/local_map`；FAST-LIO 侧 `gnss_aid_enable` 关闭。本文下方
> 的 `map` 系数据流是 V2 早期记录，当前以 **[ENU_B2.md](ENU_B2.md)** 为准。

---

## 1. 一页结论

| 项 | 迁移前 | 迁移后 |
| --- | --- | --- |
| 位姿 | `/odom` twist 积分 + IMU yaw + 高度 ICP（+GNSS 门控） | **FAST-LIO2 iEKF**（LiDAR-IMU 紧耦合） |
| 局部图 | `LocalMap` 2.5D 高程栅格（0.15 m / R=15 m / 距离窗 10 m） | **FAST-LIO ikd-Tree，15 m 球**，发布 `/lio/local_map` |
| A3D 输入 | 原始点云 + 地图融合 + 自身水平化 | `/lio/local_map`（已重力对齐）+ `map→base_link` |
| 里程计代码 | `local_map.py`、`odom_*`、`a3d_odom`、`odom_gate`、GNSS 融合 | **全部删除** |
| 建图范围 | 15 m 滚动栅格 | 发布 15 m 球；树受 `Delete_Point_Boxes` 约束（当前关闭），不再对活树 `Build()` |
| 实测 LIO 精度 | — | 40 s 直行+转向：位置 **4–9 cm**，航向 **<0.5°** |
| 冒烟任务 | — | `obst_boulder` A3D-E **ARRIVED 0.36 m / 75.5 s** |

---

## 2. 新数据流

```
/livox/lidar/points (PointCloud2, 10 Hz) ─┐
/livox/imu (200 Hz) ──────────────────────┤
                                          ▼
                                   fast_lio (C++ iEKF)
                                   ├─ TF  map → lio_body
                                   ├─ /lio/odometry        (10 Hz)
                                   ├─ /lio/local_map       (15 m 球, 5 Hz, map 系)
                                   └─ /lio/cloud_registered{,_body}
                                          │
                     TF map→base_link（静态 lio_body→base_link）
                                          ▼
                                   a3d_node / a3d_e_node
                                   ├─ 取 6 m 球内点 → 去 yaw → 重力水平车体系
                                   ├─ SS-Map / DBSCAN / SVD / TFSI / TFSH / TFSF / λ
                                   └─ /a3d/motion_setpoint → lower_bridge
```

A3D 的 20 Hz 定时器不再做地图融合：它只是把 FAST-LIO 最新局部图裁到 6 m、
按 yaw 旋转到车体系、0.2 m 体素降采样，然后跑原有 A3D 七模块。

---

## 3. FAST-LIO2 的来源与改动

源码：`hku-mars/FAST_LIO`（FAST-LIO2）+ ROS 2 移植 `Ericsii/FAST_LIO_ROS2`，
vendored 到 `src/fast_lio/`（含 `ikd-Tree`、`IKFoM_toolkit`）。相对上游的改动：

1. **只保留 PointCloud2 输入**
   - 删除 `livox_ros_driver2` 依赖、`CustomMsg`/AVIA/MID360 分支；`lidar_type: 5`
     走 `default_handler`，兼容 `x y z intensity ring`。
2. **GZ 仿真没有逐点时间**
   - 上游 `lidar_end_time = beg + 0` 会导致 `sync_packages()` 给初始化器一个空 IMU
     批；把 `lidar_mean_scantime` 初始化为 0.1 s（10 Hz），点 `curvature=0`
     （仿真扫描是瞬时的，不做畸变补偿）。
3. **IMU 初始化鲁棒化**
   - 只接受 `| |a|−9.81 | < 1.5` 且 `|ω| < 0.5` 的样本；机器人出生下落/落地冲击
     不会再把 `mean_acc` 拉成 0（原来的 `S2(-mean_acc/|mean_acc|·g)` 会出 NaN）。
4. **重力对齐输出 `R_align`**
   - FAST-LIO 的世界系是初始 IMU 系，可能因出生姿态而倾斜；EKF 初始化后取
     `state.grav`，用最小旋转把重力转到 `−Z`，只作用于**输出**（odom / TF /
     map cloud），内部 ikd-Tree 仍在 LIO 世界系，距离裁剪不受影响。
5. **15 m 球代替全图**
   - 最初实现是每 0.5 m/2 s flatten+`Build()` 重建 15 m 球，但 `Build()` 与
     ikd-Tree 的内部重建线程冲突，会抛 `Father ptr incompatible` 并崩溃。
   - 现实现：ikd-Tree 只用 `Delete_Point_Boxes` 裁立方体（`prune_tree_enable`
     当前为 false，树随运行增长）；另维护世界系 `local_map_cloud`，每秒按
     `‖p−pos‖ ≤ 15.5 m` 裁剪并 0.2 m 体素化。
   - `publish_local_map()`：再按 `≤15.0 m` 过滤后发布 `/lio/local_map`（map 系）。
6. **话题/坐标系参数化**
   - `lio.map_frame`（默认 `map`）、`lio.body_frame`（默认 `lio_body`）；
   - 输出 `/lio/odometry`、`/lio/local_map`、`/lio/cloud_registered(_body)`、
     `/lio/path`。
7. **删除 Python/matplotlib 调试依赖**，`Pose6D` 消息改成普通 struct，去掉 rosidl
   代码生成。

---

## 4. TF 树与坐标系

```
map ──(FAST-LIO, 10 Hz)──> lio_body ──(static, 5°)──> base_link
                                                        ├── livox_frame
                                                        ├── imu_link
                                                        └── gnss_link
```

- `lio_body` = Mid-360 内置 IMU 系（URDF 中相对 `base_link`：`x=0.02, z=0.107`，
  俯仰 `+5°`）。
- 静态变换 `lio_body → base_link`：`t=(-0.010598, 0, -0.108336)`，
  `rpy=(0, -5°, 0)`。
- `map` 由 FAST-LIO 的 `R_align` 保证 **z 轴重力向上**；A3D 只需去掉 `base_link` 的
  yaw，就得到重力水平车体系。
- 仿真里的 `odom_tf.py` 在 A3D/A3D-E launch 中通过 `publish_odom_tf:=false` 关闭，
  否则 `base_link` 会有两个父节点。

---

## 5. 删除的代码 / 参数

**删除的文件**

| 文件 | 原因 |
| --- | --- |
| `a3d_nav/local_map.py` | 2.5D 栅格 + 预测 + 高度 ICP 全部由 FAST-LIO 取代 |
| `a3de_deploy/odom_relay.py`、`odom_math.py`、`scripts/a3de_odom` | 指令级航位推算 |
| `a3de_deploy/test/test_odom.py` | 同上 |
| `integration-final` 分支的 `a3d_odom.py`、`odom_gate.py`、`gnss_fix.py` | 合并到该分支时同样删除 |

**删除的参数**：`odom_topic`、`use_odom_twist`、`icp_mode`、`icp_iters`、
`map_enabled`、`use_map_for_a3d`、`map_res`、`map_half_extent`、`map_radius`、
`map_window*`、`max_point_range`、`min_point_range`、`cloud_topic`、`imu_topic`
（A3D 侧）；`twist_topic/frame_id/child_frame_id/rate/command_timeout/publish_tf/
v_scale/w_scale`（部署侧）。

**新增的参数**：`local_map_topic`、`map_frame`、`base_frame`、`map_timeout`。

---

## 6. 参数

`src/fast_lio/config/lio_sim.yaml`（仿真）与 `lio_robot.yaml`（实车）：
- `preprocess.lidar_type: 5`、`blind: 0.40/0.35`、`max_range: 15/20`；
- `lio.local_map_radius: 15.0`、`rebuild_dist: 0.5`、`rebuild_period: 2.0`；
- `filter_size_surf/map: 0.20`；
- `mapping.extrinsic_est_en: false`（雷达/IMU 同体安装，T≈0、R=I）。

`a3d_params.yaml` 的新接口：
```yaml
local_map_topic: /lio/local_map
map_frame: map
base_frame: base_link
map_timeout: 1.0
r_min: 0.6          # 原来的 1.0 m 在 LIO 3D 图上会留下 1 m 近场盲区
warmup_frames: 60   # 给 LIO 约 3 s 初始化
```
A3D-E 的算法参数**保持原值**（`d2_enabled: false`、`detect_grace_frames: 1200`）。
当前调试版已把 D2 打开（`d2_enabled: true`、`detect_grace_frames: 200`），
用于“规划端认为自由、车顶住墙角”的物理卡死。

---

## 7. 运行与验证

```bash
cd ugv_tracked_sim
colcon build --symlink-install
source install/setup.bash

# 仿真：FAST-LIO + A3D-E
ros2 launch a3d_nav a3d_e_demo.launch.py headless:=true rviz:=false \
  world:=obst_boulder.sdf goal_x:=12 goal_y:=0 spawn_z:=auto

# 只跑 LIO（bag 回放/台架）
ros2 launch fast_lio lio.launch.py use_sim_time:=true

# 实车
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8 goal_y:=0
```

验证记录：

| 项 | 方法 | 结果 |
| --- | --- | --- |
| LIO 精度 | 仿真直行 0.2 m/s 15 s + 原地 0.5 rad/s 4 s + 直行 10 s，对比 `/odom_true` | 位置 0.04–0.09 m，航向 <0.5°（转向瞬间 <3.5°） |
| 局部图 | `/lio/local_map` 频率/半径 | 5 Hz，≤15 m，约 1.5–2.3 万点 |
| 规划 | A3D 单帧 | 35–105 ms（N=24，~2–3 k 点，受 VM 负载影响） |
| 任务 | 见 HANDOVER §5 | boulder/corridor/field ARRIVED（真值 0.48–1.05 m）；course/slalom 仍 STALLED，原因见 HANDOVER §6 |

---

## 8. 已知限制（迁移后需要继续调的）

1. **`obst_field` 的密集石阵会退化**：新 3D 图把岩石侧面判为 0.45 m 高差障碍，
   A3D 的 15° 扇区 + 0.57 m 走廊在 1.5 m 间隙里找不到通路，D2 触发逃逸后又会回到
   同一石阵。旧 2.5D 图把岩石压成“顶面”，等价于允许从旁边挤过去。
   这是 A3D/A3D-E 的场表达问题，不是 LIO 精度问题。
2. **近场**：`r_min=0.6` 仍意味着 0.6 m 内的障碍不可见；`blind=0.4` 是 LIO 侧。
3. **算力/时序**：FAST-LIO + Gazebo（llvmpipe）+ 三个 Python 节点在 4 GB VM 上
   会把 A3D 的 20 Hz 控制环拖到 5–10 Hz；单帧 `evaluate` 本身 34–45 ms（4.5k 点、
   安静机器），但高负载下会到 150–300 ms，导致绕障时转向滞后、重复绕圈。
   上车（RK3588）前需要实测，必要时降 `point_filter_num`/`filter_size_map` 或
   把 A3D 热路径移到 C++。
4. **仿真扫描是瞬时的**：没有逐点 `offset_time`，FAST-LIO 不做运动畸变补偿；
   0.28 m/s 下影响很小，高速或强机动时坡度会抖。
5. **10 Hz 位姿 + 5 Hz 局部图**：A3D 的 20 Hz 规划在两次 LIO 更新之间复用同一
   位姿；0.28 m/s 下最大 2.8 cm 滞后。
6. **`/lio/odometry` 不是真值**：`runs/run.csv` 记录的是 LIO 位姿；要与 Gazebo
   真值对比，需要另录 `/odom_true`。
7. **实车 IMU/雷达外参**：当前按“同体安装、R=I、T≈0”配置；换安装件后必须重新
   标定 `extrinsic_T/R`，否则紧耦合会慢慢拉偏。
