# A3D-E v2.1-deploy-ready 交付说明

> **Tag**：`v2.1-deploy-ready`<br>
> **日期**：2026-12-09<br>
> **分支**：`feat/enu-b2`<br>
> **定位**：当前**综合最推荐上车**的归档版本。注意：它不是“所有场景都最优”的
> 单一算法，而是**一份 A3D/A3D-E 代码 + 两套局部图/里程计源 + 实车部署层**，
> 按场景选源。

## 1. 这个版本包含什么

| 层 | 内容 |
| --- | --- |
| 规划 | 统一 A3D / A3D-E，一份代码、一套参数；D1–D4、虚拟扇区、侧向链、分级逃逸、盲逃逸、close-goal、goal-side |
| 源 A：V1.5 | `/odom` + IMU + 0.15 m 2.5D `LocalMap`（R=15 m，10 m 距离窗）；`icp_mode=none`；**P0 yaw：ZARU + 零偏补偿** |
| 源 B：V2 | FAST-LIO2 iEKF + 15 m 3D `M1` → 0.2 m 2.5D `M2` + 1 Hz 门控 GNSS `[E,N,ψ]` ENU EKF |
| 实车 | `a3de_deploy`：`a3de_robot.launch.py`、preflight、串口、转向标定、systemd/udev |
| 仿真 | `ugv_gazebo` + Livox Mid-360 模型 + 160 m 起伏地形；仅开发机需要 |
| 证据 | 同条件 36-run A/B、论文稿、P0 对照、113 项测试 |

## 2. 上车怎么选源

| 场景 | 推荐源 | 理由 |
| --- | --- | --- |
| 平地、短程、开阔、GNSS 良好 | **V2 `fastlio_m2`** | 几何丰富，FAST-LIO2 准；M2 已修 3D 墙面场表达；`a3de_deploy` 可直接上车 |
| 坡面、凹腔、长程、几何稀疏/平坦 | **V1.5 `localmap_v15` + `yaw_source=fused`** | 2.5D 局部图 + `/odom` 在退化几何下更稳；P0 压住 6 轴零偏 |
| 不确定/混合场景 | 先用 V2；出现 `No Effective Points`、LIO 跳变、长距离漂移时切 V1.5 | 两源共用同一 A3D-E，切换成本低 |
| 必须只选一个 | **短程平地选 V2；长程/起伏选 V1.5** | 论文结论是条件性的，不存在全局最优 |

> `a3de_deploy` 当前只编排 V2（FAST-LIO2 + M2 + ENU）。V1.5 的 P0 已在
> 仿真/统一对照中验证；实车 V1.5 还需要把 `/odom`（轮速）与 IMU 接入同一个
> 机器人 launch，属于 P1 的集成工作，不在本 tag 的 `a3de_deploy` 默认路径里。

## 3. P0 yaw：为什么值得上车

V1.5 原来 `pose[3] = imu_yaw`，6 轴 IMU 的 yaw 是相对航向，零偏会积分成航向漂移。
P0 做了：

1. odom 时间戳对齐 IMU；
2. 静止 ZARU 估计 `bias_z`；
3. `yaw = imu_yaw + yaw_corr`，`yaw_corr += -bias_z·dt`；
4. 零偏死区，理想 IMU 下不引入修正；
5. 轮速 yaw 只做诊断/打滑标记，不把轮距/打滑误差灌回航向。

启用方式：

```bash
YAW_SOURCE=fused ./runs/compare/run_compare.sh v15 obst_field 180 p0 7
```

参数与标定见 **[docs/YAW_P0.md](YAW_P0.md)**。默认仍是 `yaw_source=imu`，保证
历史 36-run 论文对照可复现。

## 4. 验证摘要

**测试**：`colcon test-result` 为 **113 tests, 0 errors, 0 failures**。

**同条件 A/B**（1 m GNSS、1 m 到达、16 Hz、scan off）：

| 世界 | V1.5（S15） | V2（S2） | 备注 |
| --- | ---: | ---: | --- |
| `flat` 无特征平地 | **3/3** | 3/3 | S2 raw LIO max 30.1–30.7 m；ENU 掩盖了漂移 |
| `obst_field` | 5/5 | 5/5 | S2 LIO 0.15–2.13 m |
| `a3d_course` | **4/4** | 1/4 | S2 连续 LIO 39–90 m；另有 757 m / 3.5×10⁴ m 发散 |
| `concave` | **2/3 规划，1/3 真值** | 0/3 | S2 LIO 8.4–129 m；`cells=0` 是 3D 场表达问题 |
| `obst_slalom3` | 2/2 | 1/2 | S2 有一次 LIO 健康但 A3D 仍停住的反例 |
| `trap` | 0/1 | 0/1 | S2 LIO 数值爆掉 29,875 m |

**P0 对照**（同 world/seed，误差对同一次 run 的 `/odom_true`）：

| world | `imu` RMSE / max | `fused` RMSE / max |
| --- | ---: | ---: |
| `obst_slalom3` seed 1 | 0.06° / 0.60° | **0.05° / 0.59°** |
| `obst_field` seed 7 | 0.05° / 0.66° | **0.05–0.06° / 0.44–0.72°** |

仿真 IMU 理想，所以 P0 在仿真里主要证明“不退化”；零偏收益由合成零偏测试
（legacy >1.5 rad vs fused <0.12 rad）和实车标定确认。

## 5. 实车上车清单

```bash
# 车上工作区只需 a3d_nav + fast_lio + a3de_deploy
colcon build --packages-up-to a3d_nav fast_lio a3de_deploy \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 1) 自检（不驱动车轮）
ros2 run a3de_deploy a3de_preflight

# 2) 转向增益标定（车轮会转，留 1.5 m）
ros2 run a3de_deploy a3de_bench_turn --pose-topic /lio/odometry

# 3) 跑任务（V2）
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=8.0 goal_y:=0.0
```

上车前必须确认：

- 硬件急停能在软件之外切断履带；
- `/livox/imu` ≥150 Hz，`|a|≈9.8`；`/livox/lidar` ≥7 Hz；
- `map→base_link` 可查，LIO 协方差非零；
- `predict_w_scale` 用 `a3de_bench_turn` 标定；
- `v_max` 不超过 0.26–0.28 m/s；
- `initial_psi` 与车头朝向一致（ENU +x 为 0）；
- 日志目录可写，长跑监控 LIO 内存（+10–13 MB/min）。

V1.5 实车路径额外需要：

- `/odom` 由轮速编码器提供，`use_odom_twist=true`；
- 标定 `yaw_imu_offset`、`yaw_imu_scale`、`yaw_static_hold`；
- 设置 `yaw_source=fused`；
- 先做 10–20 m 直线和原地 360° 验证，再跑长距离。

## 6. 已知边界（不要过度承诺）

- V2 在凹腔/坡面仍会失败：3D 场表达 + FAST-LIO 退化是两层问题，M2 只修前者。
- V1.5 的 P0 只修零偏，不修尺度、温度、磁干扰、轮速打滑；没有绝对航向，
  长距离仍会漂。
- 仿真结论不能直接等价实车：`/odom` 在仿真中较理想，真实履带会打滑。
- 本 tag 的 `a3de_deploy` 默认是 V2；V1.5 实车集成是下一步 P1。
- 推荐下一步：2 km 现场长跑；若仍漂，优先双天线 RTK 航向 / 磁力计 / 轮速 ESKF。

## 7. 归档与复现

```bash
git fetch --tags
git checkout v2.1-deploy-ready

# 统一对照（需要 Gazebo）
./runs/compare/run_compare.sh v15 obst_field 180 baseline 7
YAW_SOURCE=fused ./runs/compare/run_compare.sh v15 obst_field 180 p0 7

# 论文与指标
python3 runs/compare/analyze_paper.py --root runs/paper_compare \
        --out docs/paper/metrics.csv
```

相关文档：

- [README §0 版本总览](../README.md)
- [docs/OUTDOOR_LOCALMAP_STABILITY.md](OUTDOOR_LOCALMAP_STABILITY.md)
- [docs/YAW_P0.md](YAW_P0.md)
- [docs/ENU_B2.md](ENU_B2.md)
- [src/a3de_deploy/README.md](../src/a3de_deploy/README.md)
