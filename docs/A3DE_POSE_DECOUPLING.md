# A3D 控制帧与 FAST-LIO 位姿解耦（履带递推 + LIO 锚点覆盖）

> 日期：2026-12-01　分支：`Host_Computer_fastlio`
> 目标：A3D 控制帧率 `fr2` 与 FAST-LIO 位姿帧率 `fr1` 解耦；
> `fr1 ≤ 激光雷达频率（10 Hz）`，`fr2` 可独立设定（示例 `fr1=4, fr2=16`）。
> 每个控制帧用履带指令临时递推位姿，每个 LIO 帧用 LIO 位姿**硬覆盖**递推结果。

---

## 1. 现状与问题

当前 `a3d_node._control_step()` 每个控制帧（`control_rate_hz=20`）都调用
`_pose_from_tf()` 取 `map→base_link` 的最新 TF：

- TF 由 FAST-LIO 以 **10 Hz** 更新，控制环 20 Hz → **约一半的控制帧拿到的是同一帧位姿**；
- 位姿在两次 LIO 更新之间是"零阶保持"，按 0.28 m/s 最大 2.8 cm 的台阶；
- 控制帧率被迫与 LIO 帧率绑定，"LIO 慢/丢帧"直接变成"控制慢/停"。

## 2. 目标

| 符号 | 含义 | 取值 |
| --- | --- | --- |
| `fr1` | LIO 绝对位姿锚点频率 | ≤ 10 Hz（激光频率），可配置为 4 Hz |
| `fr2` | A3D 控制帧频率 | 与 `fr1` 解耦，示例 `4×fr1 = 16 Hz` |
| `Δ = 1/fr1` | 两个锚点之间的递推窗口 | 100 ms（fr1=10）或 250 ms（fr1=4） |

要求：`fr2` 改变不影响定位语义；`fr1` 改变只影响递推窗口长度，不改变控制节奏。

## 3. 方案：锚点 + 递推

```
时间轴（示例 fr1=4 Hz, fr2=16 Hz，▲ = LIO 锚点，· = 控制帧）

▲────────·────·────·────▲────────·────·────·────▲
锚点覆盖            指令递推            锚点覆盖
```

每个控制帧 `t_k`：

1. **递推**：用上一帧下发的履带指令 `(v_{k-1}, ω_{k-1})` 积分 `dt = t_k − t_{k-1}`
   ```
   ψ_mid = ψ + ½ ω dt
   x += v cos(ψ_mid) dt
   y += v sin(ψ_mid) dt
   ψ  = wrap(ψ + ω dt)
   ```
2. **锚点覆盖**：若 `t_k` 到达新的 LIO 帧（TF 的 `header.stamp` 变化，且满足
   `pose_update_hz` 节流），则
   ```
   (x, y, ψ) ← (x_lio, y_lio, ψ_lio)        # reset_blend = 1.0，硬覆盖
   ```
   覆盖前记录 `|p_pred − p_lio|` 作为递推误差诊断。
   覆盖后再按**锚点年龄** `t_now − stamp` 前推一次（LIO 帧的时间戳是采集时刻，
   不是 A3D 看到它的时刻），让位姿对齐到当前控制帧，消除每次重置的固定滞后。
3. **规划**：用递推后的位姿做 6 m 车体系变换、目标方位/距离、A3D 七模块与 A3D-E 状态机。
4. **下发**：`_drive()` 产生 `(v_k, ω_k)`，保存为下一帧递推的输入。

`z` 不递推：局部图与坡度在重力系，`z` 直接用 LIO 值。

### 3.1 为什么硬覆盖

- 递推只是"填补锚点之间的空白"，不是第二个定位源；锚点到达时必须回到绝对位姿，
  否则误差会无界累积。
- 覆盖误差 = 递推窗口内的模型误差（指令比例、履带打滑、量化），正常应在厘米级；
  若该误差持续偏大，说明 `predict_v_scale / predict_w_scale` 需要标定或指令链有延迟。

### 3.2 可选软覆盖

`predict_reset_blend ∈ (0,1]`：`1.0` 为硬覆盖（默认），小于 1 时按比例吸向 LIO，
用于 LIO 跳变较大的场合（会牺牲收敛速度）。

## 4. 数据流

```
FAST-LIO ── TF map→base_link (fr1) ──┐
                                     ├─► PosePredictor.reset()   ← 锚点
/a3d/motion_setpoint (fr2) ──────────┘
                                     ├─► PosePredictor.predict(dt, v, w)  ← 控制帧之间
                                     ▼
                          pose = 递推位姿（x,y,yaw）+ LIO z
                                     ▼
                     A3D 七模块 / A3D-E → /a3d/motion_setpoint
                                     └─► /a3d/odometry（诊断用，递推位姿）
```

- 位姿源仍是 FAST-LIO，局部图坐标系不变；递推位姿与 LIO 位姿同系。
- 新增 `/a3d/odometry`（`nav_msgs/Odometry`，`map→base_link`）用于观察递推轨迹。

## 5. 参数

`a3d_params.yaml` 新增：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `pose_predict` | `true` | 关闭则退化为原来的"直接用 LIO TF 位姿" |
| `pose_update_hz` | `0.0` | 锚点节流；`0` = 接受每个 LIO 帧；设 `4.0` 即 `fr1=4` |
| `predict_max_dt` | `0.25` | 单帧递推的最大 `dt`，防止长停顿后跳变 |
| `predict_v_scale` | `1.0` | 履带前进比例标定 |
| `predict_w_scale` | `1.0` | 履带转向比例标定（实车转向效率） |
| `predict_reset_blend` | `1.0` | 锚点覆盖系数，`1.0` = 硬覆盖 |
| `control_rate_hz` | `16.0` | `fr2`（原 20 Hz） |

> `fr1` 由 LIO 实际发布频率决定（当前 10 Hz）；`pose_update_hz` 只是 A3D 侧的消费节流。
> 若要真正降低 LIO 计算量，应在 FAST-LIO 侧降频（另议）。

## 6. 边界与失败处理

| 情况 | 行为 |
| --- | --- |
| 还没有 LIO 锚点 | 不规划、不发指令（保持现有 WARMUP 语义） |
| TF 暂时不可用 | 本帧不规划（保持现有行为），递推状态保留 |
| LIO 丢帧 > `1/fr1` | 继续递推，`predict_max_dt` 限制单帧步长；递推误差随窗口增大 |
| LIO 位姿跳变 | 硬覆盖会带来一次位姿跳变；`/a3d/odometry` 与 `pred_err` 日志可观测 |
| 指令为 0（STALLED/ARRIVED） | 递推速度为 0，位姿保持 |

## 7. 验收

1. **单元测试**（`test/test_pose_predictor.py`）：直线、圆弧、`dt` 截断、yaw 环绕、
   硬/软覆盖、锚点节流、误差统计。
2. **仿真**：`obst_field` 跑 120 s，检查
   - 控制环 ≈ `fr2`（16 Hz），`/a3d/odometry` 频率一致；
   - 锚点覆盖率 ≈ `fr1`（10 Hz 或按 `pose_update_hz` 节流）；
   - `pred_err` 均值 < 5 cm（fr1=10）/ < 10 cm（fr1=4）；
   - 任务仍 ARRIVED，真值终点误差不劣于改动前。
3. **对照**：`pose_predict=false, control_rate_hz=20` 复跑同一场景，确认基线语义不变。

## 8. 风险

- **指令比例误差**：桥接层把 `(v, ω)` 离散成 `F/L/R` 动作，低速/原地转时有死区；
  递推误差在长窗口（fr1=4）会被放大，需要用 `predict_v_scale/w_scale` 标定。
- **硬覆盖跳变**：LIO 在大漂移后回拉时会产生一次明显跳变，规划器会看到"瞬移"；
  必要时把 `predict_reset_blend` 调到 0.5–0.8，或对覆盖做限幅。
- **与 A3D-E 计数器的关系**：D1–D4 仍按控制帧计数（`fr2` 变化会影响 200 帧≈10 s
  这类口径），本设计不改变判据阈值，但 `fr2=16` 时同样帧数对应的时间变长 25%。
- **D2“位置停滞”判据**：D2 用 `pose` 的窗口位移判断物理卡死；递推会在锚点之间
  产生厘米级"假前进"，但每个 LIO 锚点会把它拉回真实位置，10 s 窗口的净位移仍≈0。
  若实车打滑严重（递推远大于锚点修正），建议 D2 直接改用 LIO 锚点序列做判据。
- **本设计不改善 LIO 精度**，只解决控制帧与位姿帧的耦合与时序台阶。

---

## 9. 实测结果（2026-12-01，`obst_field`，真值 `/odom_true`）

| 试验 | 配置 | 控制环 | 锚点率 | 位姿零步占比 | 步长 p95 | 对真值 ATE 均值/最大 | 结果 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| C | 基线：`pose_predict=false`，20 Hz | 19.86 Hz | 10 Hz（直接用 TF） | **50%** | 4.1 cm | 1.29 / 1.87 m | ARRIVED |
| A2 | 16 Hz + 递推，`pose_update_hz=0` | 15.98 Hz | 10.3 Hz | **3%** | 3.8 cm | 0.21 / 0.48 m | ARRIVED |
| A3 | A2 + 锚点年龄补偿 | 16.00 Hz | 9.6 Hz | **5%** | 3.5 cm | 0.19 / 0.37 m | ARRIVED |
| B | `fr1=4`（实际 3.3 Hz）+ 16 Hz | 15.89 Hz | 3.3 Hz | **6%** | 5.2 cm | 1.02 / 1.98 m | ARRIVED |

- **零步占比 50% → 3–6%**：基线每个 LIO 帧被两个控制帧复用（台阶），
  递推后每个控制帧都有位移，台阶消失；步长中位数 1.7 cm ≈ `v_max × 1/fr2`。
- **ATE 不是单调可比**：四次运行的 GNSS 噪声不同（0.9 m 量级），
  A2/A3 明显好于 C 有运气成分；能复现的结论是"位姿连续、控制帧解耦"。
- `fr1=3.3 Hz` 是 `pose_update_hz=4` 在 10 Hz LIO 上的量化结果（每 3 帧取 1 帧），
  `fr1 ≤ 请求值`，符合设计。
- `pred_err` 在加入锚点年龄补偿后会包含"前推量"（`v × age`），
  因此 A3 的 2.0 cm 略大于 A2 的 1.6 cm，属指标口径变化，不是精度退化。

复现命令：

```bash
OUT_BASE=/tmp/a3de_pred TRUTH_LOG=/tmp/a3de_pred/obst_field/a3de_pred_a3/truth.csv \
  DUMP_EVERY=100000 ./runs/run_one.sh obst_field a3de 120 pred_a3 7 auto 14 0

# fr1=4 / fr2=16
POSE_UPDATE_HZ=4.0 ... ./runs/run_one.sh obst_field a3de 140 pred_b4 7 auto 14 0
# 基线
POSE_PREDICT=false CONTROL_HZ=20 ... ./runs/run_one.sh obst_field a3de 140 pred_c_base 7 auto 14 0
```
