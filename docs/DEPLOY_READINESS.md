# FAST-LIO2 + A3D-E 实机部署：风险、仿真验证与 deploy-ready 说明

> **2026-12-09 更新**：实车部署已替换为 **V3**（V1.5 2.5D + P0 + GNSS ENU，
> 无 LIO）；本文件是 V2 的历史风险记录。V3 部署见
> [src/a3de_deploy/README.md](../src/a3de_deploy/README.md) 与
> [docs/V3_GNSS_LOCALIZATION.md](V3_GNSS_LOCALIZATION.md)。
>
> 日期：2026-12-02　分支：`Host_Computer`（本文件随 deploy-ready 版本提交）
> 基线：`Host_Computer_fastlio` @ `80694a5`（位姿解耦 + 16 Hz 控制帧）
> 目标硬件：RK3588/Jetson 级 arm64 + Livox Mid-360 + STM32F407 RRC 履带底盘 + GNSS
> 结论：**仿真侧能覆盖的项已覆盖并修复了 3 个会直接挡住上车的问题**；
> 仍有 7 项只能在实车上确认（见 §7）。

---

## 0. 一页结论

| 判定 | 内容 |
| --- | --- |
| ✅ 可用 | 打滑/转向增益误差/指令延迟/死区组合下仍能到达（S1/S2）；LIO 中断 3 s 能停车并恢复；串口协议回环全过；树裁剪后地图有界 |
| ✅ 已修 | `preflight`/`bench` 发 `/lower/cmd` 在实车上是**死话题**（仿真传输层才用）→ 改为直接开 UART；串口晚开错过 `READY` → 每 3 s 轮询 `STATUS ready=1`；LIO 恢复时 24 cm 位姿跳变 → 单锚点最大修正 0.10 m |
| ⚠ 必须上车确认 | 真实点云密度下的算力（仿真只有约 1/6 的点）、LiDAR-IMU 外参、IMU 噪声参数、时间同步、GNSS 质量、急停链路、长跑内存平台期 |
| ⛔ 不在本轮 | 全局地图/重定位、RTK 绝对目标、多传感器融合、C++ 化 A3D 热路径 |

---

## 1. 实机与仿真的差异（风险来源）

| 维度 | 仿真 | 实车 | 影响 |
| --- | --- | --- | --- |
| 点云 | 640×32 射线，仅 ~3.5k 有效点/帧 | Mid-360 ~200k 点/s（≈20k/帧） | LIO 预处理/ICP 负载约 6× |
| 逐点时间 | `curvature=0`，不做畸变补偿 | 驱动给 `offset_time` | 高速/急转时坡度与位姿会抖 |
| IMU | 理想安装、噪声可配 | 内置 IMU，外参与噪声未知 | 外参错 → 姿态/漂移；噪声参数错 → 滤波发散或滞后 |
| 时间 | `/clock` 仿真时钟 | 系统钟 + LiDAR 时间 | 锚点年龄补偿与 TF 查询依赖两者一致 |
| 地面 | 高度图，摩擦理想 | 草地/沙地打滑、履带张紧变化 | 递推比例误差、D2 判据 |
| 下位机 | `lower_emulator`（50 Hz 软仿真） | STM32 100 Hz 速度环 + UART 115200 | 延迟、死区、`READY` 握手 |
| 算力 | 8 核 x86 VM（llvmpipe） | RK3588 8 核 ARM | 绝对耗时不同，需实测 |

---

## 2. 风险矩阵

等级：**P0** = 上车前必须处理；**P1** = 首跑必须观察/标定；**P2** = 已知限制，可接受。

### 2.1 感知 / FAST-LIO2

| # | 风险 | 等级 | 影响 | 缓解 / 现状 |
| --- | --- | --- | --- | --- |
| A1 | 实机点云约 6×（20k/帧） | **P0** | LIO 单帧 12 ms → 可能 40–70 ms，10 Hz 跟不上；位姿时延增大 | `point_filter_num: 1`→2/3、`max_range` 20→15、`filter_size_surf` 0.2→0.25；上车先看 `/lio/odometry` 是否稳 10 Hz |
| A2 | 逐点时间戳未验证 | P1 | 运动畸变补偿可能错误（时间单位/字段） | 实车看静止时坡度噪声；`timestamp_unit: 3` 需与驱动一致；必要时 `time_offset_lidar_to_imu` |
| A3 | LiDAR-IMU 外参写死为零 | **P0** | 姿态/漂移系统性偏差 | `lio_robot.yaml` 的 `extrinsic_T/R` 必须按实际安装标定；Mid-360 内部 IMU 与雷达有固定偏移，不能当 0 |
| A4 | IMU 噪声参数是仿真值 | P1 | 滤波过信/过松，yaw 抖或跟不住 | `lio_robot.yaml` 已放宽 `acc_cov=0.10`、`gyr_cov=1e-3`；上车用静止 30 s 数据复核 |
| A5 | LiDAR 时间与系统钟不同步 | **P0** | A3D 的锚点年龄补偿会把位姿推错；TF 查不到 | `preflight` 新增 `time` 检查（差 >0.5 s 直接 FAIL）；驱动侧开时间同步或 NTP |
| A6 | 近场盲区 0.35/0.6 m | P1 | 低矮/贴边障碍看不见 | 保持 `r_min=0.6`；贴边任务降速；必要时加超声/防撞条 |
| A7 | 坡上启动重力对齐 | P1 | 地图 z 倾斜，坡度门控误判 | 上车停在平地再上电；`preflight` 看 `|a|` 与 TF 姿态 |
| A8 | 无全局地图/重定位 | P2 | 重启后 `map` 原点变为当前位姿 | 目标必须相对"上电位姿"给定；搬运后重新上电或重定位（未实现） |

### 2.2 位姿解耦（本轮新增）

| # | 风险 | 等级 | 影响 | 缓解 / 现状 |
| --- | --- | --- | --- | --- |
| B1 | 打滑/转向增益/延迟/死区让"指令递推"偏离真实运动 | P1 | 锚点之间位姿有小误差（实测 2.4 cm） | 每个 LIO 帧硬覆盖；S1 在 0.8×速度、1.25×转向、80 ms 延迟、2 cm/0.05 rad 死区下仍 ARRIVED（99 s）；用 `predict_v_scale/w_scale` 标定后 2.0 cm |
| B2 | LIO 掉帧/短时中断 | P1 | 递推窗口变长；地图超时后停止规划 | 实测 3 s 冻结：控制行断 2.1 s、bridge 发 `S`、恢复后继续并 ARRIVED |
| B3 | LIO 恢复时位姿跳变 | **P0** | 规划器看到"瞬移"，可能急转 | 实测恢复瞬间回跳 24 cm；已加 `predict_max_correction: 0.10 m`（单锚点最大修正），复测跳变 <3 cm 且任务到达 |
| B4 | D2 位置停滞判据用递推位姿 | P1 | 打滑时可能"看起来在走" | 每个锚点回拉，10 s 窗口净位移仍≈0；若实车打滑严重，改用 LIO 锚点序列判定（未实现） |
| B5 | `fr2=16 Hz` 改变 A3D-E 帧计数口径 | P2 | 200 帧从 10 s 变 12.5 s | 文档已注明；必要时按秒重标 `detect_grace_frames` 等 |
| B6 | 目标坐标依赖上电位姿 | P1 | 操作员不知道"8 m"是相对哪里 | `goal_x/y` 是 map 系（上电位姿为原点）；首跑用"正前方 5–8 m"目标并目视确认 |

### 2.3 平台 / 算力

| # | 风险 | 等级 | 影响 | 缓解 / 现状 |
| --- | --- | --- | --- | --- |
| C1 | RK3588 单核性能与仿真 x86 不同 | **P0** | A3D 40–95 ms/周期 → 可能掉到 <10 Hz | 首跑记录 `proc_ms`；必要时 `control_rate_hz` 降到 12、`a3d_voxel` 0.25、关 debug |
| C2 | 内存 | P1 | 4 GB 机器上长跑吃紧 | `prune_tree_enable: true` 把树限制在 ±15.5 m 立方（有界）；实测 20 m 行驶内 RSS 仍 +13 MB/min（尚未到平台期），**需在实车 10 min 长跑复核** |
| C3 | ARM64 构建 | P1 | 依赖/PCL/OpenMP 差异 | `fast_lio` 用标准 PCL + OpenMP；按 README 在板上 `colcon build`，注意 `laserMapping.cpp` 需 `-O2`（4 GB 内存 OOM） |
| C4 | 散热/降频 | P2 | 长跑算力下降 | 记录 `/sys/class/thermal`，必要时降频策略改 performance |

### 2.4 系统集成 / 安全

| # | 风险 | 等级 | 影响 | 缓解 / 现状 |
| --- | --- | --- | --- | --- |
| D1 | `preflight`/`bench` 发 `/lower/cmd` 到不了实车串口 | **P0（已修）** | 自检永远 FAIL、标定不动车 | 新增 `serial_link.py`，两个工具直接开 `--port /dev/a3de_lower`；`/lower/cmd` 仅作仿真回退 |
| D2 | 串口晚开、错过 `READY` 广播 | P1（已修） | bridge 永远不 ready | 未 ready 时每 3 s 发 `?`；`STATUS ... ready=1` 也置 ready |
| D3 | bridge 与 preflight/bench 抢串口 | P1 | 打开失败/命令乱 | 自检流程固定用 `dry_run:=true`（不起 bridge），文档已写 |
| D4 | A3D 崩溃 | P1 | 车继续按最后指令走 | bridge 的 `setpoint_timeout=0.5 s` → 发 `S`；验证过（串口回环 0.24 s 停车） |
| D5 | bridge 崩溃 | **P0** | 下位机 `V` 模式 60 s 无指令才停 | 60 s 太长；建议固件把 `V TIMEOUT` 降到 2–3 s，或加硬件急停/遥控 |
| D6 | 急停 | **P0** | 软件失效时无法停车 | 必须有独立于软件的急停/遥控切断履带供电（README §1） |
| D7 | 启动顺序 | P1 | IMU 零偏没校准、LIO 初始化失败 | 上电静止 2–5 s 等 `READY`；`preflight` 再跑一次 |
| D8 | TF 外参 | P1 | `lio_body→base_link` 固定值（1 cm / 5°），换安装件后错 | 换雷达支架必须重测；`preflight` 检查 `map→base_link` |
| D9 | GNSS 质量 | P1 | 目标方位修正被多径带偏 | A3D 只用 GNSS 修目标方位/距离，`gnss_gain=0.05` 轻推 LIO；`preflight` 检查 fix |
| D10 | 日志/磁盘 | P2 | run.csv 16 Hz 长跑占空间 | 定期清理 `~/.ros/a3de`；`debug_dir` 默认关 |

---

## 3. 仿真验证结果

### 3.1 底盘非理想（S0/S1/S2，`obst_field`，真值 `/odom_true`）

注入：速度比例、转向比例、指令延迟、速度/角速度死区（`lower_emulator` 新增参数）。

| 试验 | 底盘注入 | 递推标定 | 结果 | 控制环 | 递推误差均值 | ATE 均值/最大 | 真值终点 |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| S0 | 理想 1.0/1.0/0/0 | 1.0/1.0 | ARRIVED 84 s | 15.97 Hz | 2.0 cm | 0.69 / 1.44 m | 0.86 m |
| S1 | 0.8×速度、1.25×转向、80 ms、2 cm/0.05 rad | 1.0/1.0 | **ARRIVED 99 s** | 15.94 Hz | 2.4 cm | 0.70 / 1.38 m | 0.45 m |
| S2 | 同 S1 | 0.8/1.25 | ARRIVED 99 s | 15.35 Hz | 2.0 cm | 0.56 / 0.92 m | 0.78 m |

**结论**：10 Hz 锚点下，递推比例误差不累积、不致命（S1 仍到达，只慢 18%）；
标定把锚点间误差从 2.4 cm 降到 2.0 cm，是"精细化"而非"安全项"。

### 3.2 LIO 中断（3 s 冻结）

| 指标 | 修复前 | 加 `predict_max_correction=0.10` 后 |
| --- | --- | --- |
| 控制行断档 | 2.13 s | 2.25 s |
| 恢复瞬间位姿跳变 | **−24 cm** | 分段收敛（<3 cm/步） |
| 停车 | bridge `direct setpoint timeout -> S` | 同 |
| 任务 | 恢复后 ARRIVED | 恢复后 ARRIVED（73 s） |

### 3.3 串口回环（无硬件）

`runs/deploy/test_serial_loopback.py`：pseudo-terminal + 假 STM32（不主动发 `READY`）。

```
[PASS] status_poll       1 "?" while waiting for READY
[PASS] ready_via_status  14 V lines after STATUS
[PASS] v_rate            14 lines in 3.0s (>=1/s heartbeat)
[PASS] rps_math          V,1.225,1.321 expected 1.225,1.321
[PASS] stop_on_timeout   S 0.24s after the setpoint stopped
```

验证了：串口传输、`V,l,r` 单位换算、`?`→`STATUS ready=1` 握手、丢 setpoint 后 0.24 s 发 `S`。

### 3.4 树裁剪与内存

`prune_tree_enable: true` 把 ikd-Tree 限制在机器人 ±15.5 m 立方内。

- 两次 90 s `a3d_course`（同一时段）RSS 斜率：**关 +13.6 MB/min / 开 +13.4 MB/min**；
- 说明：20 m 行驶还没走出立方，树仍在长；**平台期要在 >30 m 行驶后才出现**；
- 实车建议：保持 `prune_tree_enable: true`，10 min 长跑记录 RSS；若内存 <8 GB，
  可把 `local_map_radius` 降到 12 m（立方随之缩小）。

### 3.5 上电自检门禁（仿真端到端）

在仿真里以 `dry_run` 方式起 LIO + A3D（不起 bridge），跑新版 preflight：

```
[PASS] imu    200 Hz, |a|=9.84
[PASS] cloud  10.0 Hz
[PASS] lio    odom 10.0 Hz, map 4.5 Hz
[PASS] tf     map->base_link ok
[PASS] planner NAVIGATE, fr1=10.3 Hz, pred_err=1 cm, map=15221
[PASS] gnss   10.0 Hz, status=0
[PASS] lower  STATUS state=direct yaw=-8.5 ready=1 ...
RESULT: PASS
```

> 同一台 VM 在负载高时 LIO 曾掉到 7.2 Hz、GNSS 8.3 Hz（`RESULT: FAIL`），
> 这就是 A1/C1 的实机风险在仿真里的放大版；判据已改为"2 s 直接计数"，
> odom 硬门限 5 Hz（目标 10），便于区分"机器慢"与"链路坏"。

---

## 4. 本轮为 deploy-ready 做的改动

| 文件 | 改动 |
| --- | --- |
| `a3d_nav/pose_predictor.py` | 新增 `max_correction`（单锚点最大修正），`clamped` 统计 + 2 项单测 |
| `a3d_nav/a3d_node.py` | `predict_max_correction` 参数（默认 0.10 m） |
| `a3d_nav/lower_emulator.py` | 实车非理想注入：`speed_scale/yaw_scale/cmd_delay/v_deadband/w_deadband` |
| `a3d_nav/lower_bridge.py` | 未收到 READY 时每 3 s 轮询 `?`；`STATUS ready=1` 也可置 ready |
| `a3d_nav/launch/*.py` | 暴露 `sim_*` 故障注入与 `predict_v/w_scale`、`predict_max_correction` |
| `a3de_deploy/serial_link.py` | 新增：preflight/bench 直接开 UART |
| `a3de_deploy/preflight.py` | 新增 `planner`/`time`/`gnss` 检查；`lower` 改直接串口；TF 检查只强制 `map→base_link` |
| `a3de_deploy/bench_turn.py` | 直接串口；新增 4 s 直线段，输出 `predict_v_scale`；转向输出改为 `predict_w_scale` |
| `a3de_deploy/config/robot.yaml` | `control_rate_hz=16`、`pose_predict=true`、`predict_*`、`predict_max_correction` |
| `a3de_deploy/launch/a3de_robot.launch.py` | 暴露 `pose_predict/pose_update_hz/predict_*` |
| `a3de_deploy/test/test_config.py` | 校验新的位姿解耦参数 |
| `runs/deploy/` | `test_serial_loopback.py`、`test_lio_outage.sh` |

---

## 5. 上车检查清单（按顺序）

1. **急停**：按下 → 履带断电；这是所有测试的前提。
2. **供电/接线**：12 V 底盘、雷达独立供电、共地；UART tx/rx 交叉。
3. **udev**：`/dev/a3de_lower` 固定名；`dialout` 权限。
4. **驱动**：Livox `xfer_format:=1`，`/livox/lidar` 10 Hz、`/livox/imu` ≥150 Hz。
5. **时间**：`preflight` 的 `time` 检查 <0.5 s；否则先解决时间同步（A5）。
6. **外参**：按实际安装改 `lio_robot.yaml` 的 `extrinsic_T/R` 与静态 TF。
7. **dry_run 自检**：`a3de_robot.launch.py dry_run:=true` + `a3de_preflight`，
   全部 PASS 再继续。
8. **标定**：`a3de_bench_turn --pose-topic /lio/odometry` → 写
   `predict_w_scale` / `predict_v_scale` 到 `robot.yaml`。
9. **低速首跑**：`v_max:=0.15`，目标正前方 5 m，`--drive` 先验证转向。
10. **观察 3 个数**：`/a3d/status` 的 `fr1_hz`（≈10）、`pred_err_m`（<0.1）、
    `proc_ms`（<60）；`/lio/odometry` 是否稳 10 Hz。
11. **GNSS**：`preflight` 的 `gnss` PASS；目标方位修正是否平滑（无画龙）。
12. **长跑**：10 min，记录 `fastlio` RSS 是否进入平台期；不涨再放任务距离。

---

## 6. 复现命令

```bash
# 底盘非理想注入（仿真）
SIM_SPEED_SCALE=0.8 SIM_YAW_SCALE=1.25 SIM_CMD_DELAY=0.08 \
SIM_V_DEADBAND=0.02 SIM_W_DEADBAND=0.05 \
  OUT_BASE=/tmp/a3de_deploy TRUTH_LOG=/tmp/a3de_deploy/obst_field/a3de_s1/truth.csv \
  ./runs/run_one.sh obst_field a3de 150 s1 7 auto 14 0

# LIO 中断
./runs/deploy/test_lio_outage.sh 3 45

# 串口回环（无硬件）
python3 runs/deploy/test_serial_loopback.py

# 实车
ros2 launch a3de_deploy a3de_robot.launch.py dry_run:=true       # 自检用
ros2 run a3de_deploy a3de_preflight --port /dev/a3de_lower
ros2 run a3de_deploy a3de_bench_turn --pose-topic /lio/odometry
ros2 launch a3de_deploy a3de_robot.launch.py goal_x:=6 goal_y:=0
```

---

## 7. 仍需实车确认（本轮无法在仿真覆盖）

1. 真实 20k 点/帧下的 LIO 单帧耗时与 10 Hz 稳定性（A1/C1）。
2. Mid-360 的 LiDAR-IMU 外参与时间戳语义（A2/A3/A5）。
3. IMU 噪声/零偏参数与实车 yaw 漂移（A4）。P0 实现见
   [`docs/YAW_P0.md`](YAW_P0.md)：`yaw_source=fused` 做 ZARU + 零偏补偿，
   需实车确认零偏收敛和标定。
4. GNSS 多径/丢星下的目标方位修正（D9）。
5. 履带在草地/沙地的真实打滑与转向增益（B1 的实车数值）。
6. 长跑内存平台期与散热降频（C2/C4）。
7. 急停链路与 `V TIMEOUT` 的实际停车时间（D5/D6）。
