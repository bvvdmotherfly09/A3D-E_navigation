# V1.5 A3D-E yaw 漂移：P0 实现与验证

## 1. 问题

V1.5 的 `SourceV15` 原来在每一帧点云上直接执行：

```python
pose[3] = imu_yaw
```

`icp_mode=none` 时高度 ICP 不提供 yaw，因此航向完全依赖 6 轴 IMU。QMI8658 /
ICM40609 没有磁力计，yaw 本质上是陀螺积分出来的**相对航向**；零偏、温度、
安装角、时间戳任何一项都会积累成漂移（见 `docs/LOWER_INTEGRATION.md` §8.3）。

P0 的目标不是“做出绝对航向”，而是**用机器人上已有的信息把最大的零偏项压掉**，
并且不破坏现有 36-run 论文对照的可复现性。

## 2. P0 做了什么

1. **时间对齐**：odom 回调里用 `_imu_at(odom_stamp)` 取对应时刻的 IMU，而不是
   最新一帧；转弯时这能去掉一个系统性滞后。
2. **ZARU（零角速率修正）**：静止 1 s 后，用静止窗口的陀螺均值初始化
   `bias_z`，之后用一阶低通继续跟踪。
3. **偏置补偿的绝对 yaw**：

   ```text
   yaw = imu_yaw + yaw_corr
   yaw_corr += -bias_z * dt
   ```

   IMU 自己的姿态滤波器仍然是主航向（平滑、抗倾斜），只去掉它的慢零偏积分。
4. **死区**：`|bias_z| < 0.0005 rad/s` 时视为噪声，不累积 `yaw_corr`。这样在
   IMU 理想的仿真里，`fused` 与 `imu` 行为一致，不会“发明”一个修正。
5. **轮速 yaw 只做诊断/打滑检测**，不把轮速 yaw 积分灌回航向。履带/轮式在转弯
   时轮速 yaw 会积累轮距/打滑误差，直接反馈比小零偏更糟；完整融合留到 P1。

代码：

- [`src/a3d_nav/a3d_nav/yaw_fusion.py`](../src/a3d_nav/a3d_nav/yaw_fusion.py)：
  纯 Python、无 ROS 的 `YawFusion`；
- [`src/a3d_nav/a3d_nav/source_v15.py`](../src/a3d_nav/a3d_nav/source_v15.py)：
  `yaw_source=imu|fused|odom`，默认 `imu`（历史行为）；
- [`src/a3d_nav/config/a3d_params.yaml`](../src/a3d_nav/config/a3d_params.yaml)：
  `yaw_*` 参数；
- [`src/a3d_nav/launch/a3d_compare.launch.py`](../src/a3d_nav/launch/a3d_compare.launch.py)：
  `yaw_source` launch 参数；
- [`runs/compare/run_compare.sh`](../runs/compare/run_compare.sh)：
  `YAW_SOURCE` 环境变量。

## 3. 用法

默认仍是历史行为：

```bash
./runs/compare/run_compare.sh v15 obst_field 180 baseline 7
```

启用 P0：

```bash
YAW_SOURCE=fused ./runs/compare/run_compare.sh v15 obst_field 180 p0 7
```

参数（`a3d_params.yaml`）：

| 参数 | 默认 | 含义 |
| --- | ---: | --- |
| `yaw_source` | `imu` | `imu` 历史行为；`fused` P0；`odom` 仅轮速诊断 |
| `yaw_imu_offset` | `0.0` | IMU → `base_link` 的 yaw 安装角 [rad] |
| `yaw_imu_scale` | `1.0` | 陀螺尺度标定 |
| `yaw_odom_scale` | `1.0` | 轮速 yaw 尺度（诊断/直线门控） |
| `yaw_static_lin` | `0.02` | 静止线速度阈值 [m/s] |
| `yaw_static_ang` | `0.03` | 静止角速度阈值 [rad/s] |
| `yaw_static_hold` | `1.0` | 静止多久后更新零偏 [s] |
| `yaw_bias_tau` | `5.0` | 零偏低通时间常数 [s] |

## 4. 仿真对照（理想 IMU）

同一 world、同一种子、同一套 A3D-E，只改 `yaw_source`。误差是 A3D 位姿 yaw
相对同一次 run 的 `/odom_true`：

| world | `imu` RMSE / max | `fused` RMSE / max | 结果 |
| --- | ---: | ---: | --- |
| `obst_slalom3` seed 1 | 0.06° / 0.60° | **0.05° / 0.59°** | 均 ARRIVED |
| `obst_field` seed 7 | 0.05° / 0.66° | **0.05–0.06° / 0.44–0.72°** | 均 ARRIVED |

结论：在当前仿真里 `/livox/imu` 的 orientation 接近真值，P0 **不引入退化**；
`fused` 与 `imu` 统计上等价（run-to-run 约 0.01° 量级差异）。它验证的是
“没有副作用”，不是“仿真里能修漂移”。

## 5. 合成零偏验证

真实 6 轴 IMU 的零偏在仿真里没有建模，所以用单元测试注入：

- 零偏 0.05 rad/s，静止 40 s；
- `imu` 模式 yaw 漂到 **> 1.5 rad**；
- `fused` 模式 yaw 保持在 **< 0.12 rad**。

对应测试：

```bash
PYTHONPATH=src/a3d_nav:$PYTHONPATH python3 -m pytest -q \
  src/a3d_nav/test/test_source_v15.py
```

当前完整单测：`99 passed`。

## 6. 实车标定顺序

1. **安装角**：车体对准已知直线/墙面，比较 IMU yaw 与车体 yaw，填
   `yaw_imu_offset`。
2. **尺度**：原地转 360°，比较积分角与真值，填 `yaw_imu_scale`。
3. **静止零偏**：上电静止 2–5 s，确认 status 里 `yaw_bias_deg_s` 收敛。
4. **直线**：走 10–20 m 直线，确认 yaw 不随距离单调漂。
5. **打滑**：草地/沙地转弯，确认 `yaw_slip` 置位时航向不被轮速拖走。

## 7. 局限与下一步

- P0 只修**零偏**，不修尺度、温度漂移、磁干扰、轮速打滑。
- 没有绝对航向参考；长距离仍会漂，只是斜率明显变小。
- 仿真 IMU 理想，P0 的收益需要在实车 6 轴 IMU 上确认。
- P1：2D ESKF/因子图融合 IMU + 轮速 + GNSS 位置 + 非完整约束/ZUPT；
- P2：双天线 RTK 航向 / 磁力计（带校准与干扰门控）/ LiDAR yaw（带可观性门控）。

## 8. 复现命令

```bash
# P0
YAW_SOURCE=fused ./runs/compare/run_compare.sh v15 obst_slalom3 180 p0 1
YAW_SOURCE=fused ./runs/compare/run_compare.sh v15 obst_field 180 p0 7

# 对照
YAW_SOURCE=imu   ./runs/compare/run_compare.sh v15 obst_slalom3 180 baseline 1
YAW_SOURCE=imu   ./runs/compare/run_compare.sh v15 obst_field 180 baseline 7
```
