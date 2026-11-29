# 2026-11-29 室外测试（第 2 场）：清图点不动 + 挖出航向缺失

> 平台/代码：`integration-final` @ `f5e0175`（即第 1 场测试修复后的版本）。
> 录像：`bags/a3d_20261129_204439`（91.9 s，原始 540 MB）。
> 现场：热点模式（板子 10.42.0.1，PC 10.42.0.149），下发目标约 70 m 外。

## 1. 现场描述的现象

1. 其他功能正常（雷达、里程计、GNSS、底盘、推流、录像都正常）；
2. **点「清空地图」多次没反应**；
3. 车基本走不动（10 s 只挪 0.4–0.5 m），`dist` 从 70.8 m 一路涨到 76.2 m；
4. 看门狗触发 3 次自愈，每次都是 `自愈完成：0° / 45.0s（timeout）`，最后 `FAILED`。

## 2. 现象 2 的原因（直接原因，已在 `6d4d542` 修）

`webui.log` 的 14 次清图请求里 **13 次被 `reason=moving` 拒绝**（见
`data/evidence/webui_map_clear.log`）：

```
[MAP] 已清空 local-map：21251 个 cell → 0        ← 唯一成功的一次
[MAP] 车还在动（|v| 或 |ω| 不接近 0，且持续不到 1 s）→ 先停车再清图   ← ×13
```

清图服务当时要求"车已停稳 1 s"，但 A3D 导航时恒有 `v_min=0.18` 的巡航速度、
自愈时又在原地转 → 用户几乎永远等不到那一刻。**把这个安全门控放在用户操作侧是
设计错误**：现在服务自己把 setpoint 连续置零 `clear_hold`(0.4 s) 让底盘停稳，
再清图，然后自然恢复导航；只保留 `map_disabled` / `scanning` 两种拒绝。

## 3. 现象 3/4 的原因（根因，比现象 2 严重得多）

`/livox/imu` 的 `orientation` **恒为 (0,0,0,1)**、`orientation_covariance` 全 0 ——
Mid-360 的 IMU 只提供角速度/加速度，**不做姿态解算**。而 `a3d_node` 拿 IMU 四元数
当航向，于是 yaw 恒为 0。同一份 bag 的对照（`figures/fig1_yaw_vs_odom.png`）：

| t [s] | A3D 地图 pose yaw | `/odom` yaw（陀螺积分） |
|---:|---:|---:|
| 0.0 | 0.0° | -10.6° |
| 27.7 | 0.0° | -81.9° |
| 43.3 | 0.0° | +158.0° |
| 91.6 | 0.0° | -177.7° |

机器人实际转了 **360°**，而地图的 yaw 全程钉在 **0.0°**。连锁后果：

1. **点云拼接错乱**：转弯后点云仍按"没转"插入地图 → 地图被抹/错位
   （这正是第 1 场测试里怀疑的现象，根因在这里）；
2. **目标方位错**：`bearing = atan2(goal−pose) − yaw`，yaw 恒 0 → 车往错方向走，
   `dist` 越跑越大；
3. **自愈 360° 补图必然 timeout**：`ScanController` 累计的是 IMU 航向增量 = 0
   → 3 次自愈各白等 45 s（共 135 s）；
4. 坡度永远读成 0（`_gravity_up()` 同样用 IMU 四元数）。

修法（`6d4d542`）：`yaw_source: auto|odom|imu`（默认 auto）+ `a3d_core.pick_yaw()`，
IMU 无姿态时自动退回 `/odom`（a3d_odom 的陀螺积分航向）；`_gravity_up()` 退回
加速度计；启动时打一条 WARN 说明原因。

## 4. 顺带修掉的三个底盘侧问题（都在本场实测踩到）

见 `data/evidence/lower_bridge.log`：

| 现象 | 原因 | 修法 |
|---|---|---|
| `spin: L,180.0` → `lower reply: ERR` | 下位机不接受 180° 单指令 | 自转分块 180°→90° |
| 自转第一段就 `startup spin done` | 把 `WARN YAW fallback encoder`（编码器兜底提示）当 ERR 处理 | WARN 只记录，不中止 |
| 重启整套后车完全不动（`ready=False`） | 下位机只在"第一条命令之前"每 2 s 补发 READY；被启动预检的 `?` 发过命令后就不再发 | 2.5 s 收不到 READY 就主动发 `?` 探测 |

## 5. 数据与复现

```
data/csv/a3d_20261129_204439_*.csv   诊断信号（0.7 MB，字段同第 1 场，另加 yaw 列）
data/slim/a3d_20261129_204439/       瘦包（1.4 MB，可 ros2 bag play）
data/evidence/*.log                  原始日志摘录（清图拒绝 / A3D 事件 / 底盘桥）
figures/fig1_yaw_vs_odom.png         左：地图 yaw vs /odom yaw；右：转圈指令与门控状态
```

CSV 的导出脚本复用第 1 场的
[`../2026-11-29_outdoor/analysis/export_csv.py`](../2026-11-29_outdoor/analysis/export_csv.py)（本场给它加了 `yaw` 列，
第 1 场的 CSV 也已按同一脚本重新导出，字段保持一致）：

```bash
source /opt/ros/humble/setup.bash
python3 ../2026-11-29_outdoor/analysis/export_csv.py ~/work_space_A3DE/bags data/csv a3d_20261129_204439
python3 analysis/make_yaw_figure.py data/csv figures
```

原始 540 MB 的 bag 未上传（含点云），原因同第 1 场。

## 6. 验收方法（下次上车先做这个）

```bash
ros2 topic echo /a3d/status --once --field data | grep -o 'yaw[^,]*'
# 手动推车/让它原地转一下，再取一次 —— 这个 yaw 必须跟着变
```

不变就说明航向源又退化了；启动日志里应有一条：

```
[WARN] IMU 不提供姿态（orientation 恒为单位四元数，Livox Mid-360 就是这样）
       → 航向改用 /odom（陀螺积分）。若 /odom 也坏了，检查 a3d_odom。
```
