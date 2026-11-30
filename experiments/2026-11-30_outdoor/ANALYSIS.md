# 2026-11-30 试车 rosbag 分析（第一轮，离线复算）

> 数据：`bags/a3d_20261130_122621`（144.4 s / 835 MB）与 `bags/a3d_20261130_122925`（151.1 s / 873 MB）。
> 代码：`integration-final` @ `95bb7eb`（板上 `~/work_space_A3DE/a3de_host/src/a3d_nav` 与它逐字节相同）。
> 日志：`~/work_space_A3DE/.a3d_run/{a3d,lower,odom,gnss,webui}.log`。
> CSV 由 `analysis/export_csv.py` 从 bag 导出（本目录 `data/csv/`，2.4 MB，含 24 扇区逐帧 `h` 与 `flatness`）。
>
> **配合阅读**：`../../2026-11-30试车改进方案.md` —— 按现场提出的三条判断
> （可用 path 少 / 里程计该改成低频GNSS+高频惯性 / 目标吸引力不足）
> 逐条核对并给出改动清单。本文是"数据与现象"，那份是"根因定位与实施方案"。

---

## 0. 一句话结论

**导航算法本身这一轮没有坏；坏的是「清图 / 自愈」把 A3D 的内部位姿清零了，而目标点没有跟着动。**
于是车在跑到距目标 4.0 m 的位置后，被自己的第一次自愈"瞬移"回原点（`dist` 4.05 m → 15.36 m），
之后无论怎么开 `dist` 都钉在 15 m 附近 → 看门狗判 stuck → 自愈 3 次 → `NAVIGATION FAILED`。

---

## 1. 现场时间线（由三份日志对齐还原）

基准：bag1 起点 `t0 = 1796012781.615`；bag2 起点 `t1 = 1796012966.177`。

| 时刻 | 事件 |
|---|---|
| t0-332 s | `a3d_node` 启动。`stability=+20/-12/10deg flat>=0.92 require_goal=True`（参数吃到）|
| t0-332 s | `WARN IMU 不提供姿态 → 航向改用 /odom` — 11-29 那个修复生效了 |
| t0-331 s | `startup spin: waiting for lower bridge`（60 s 超时）|
| t0-311 s … t0-19 s | 操作员连续 **4 次**点「清空地图」（4676 / 15780 / 500 / 19935 / 20074 cells）|
| t0-9.9 s | 收到首个目标 `(-13.47, -7.38)` → 解除 `WAIT_GOAL` |
| t0 | **开始录 bag1** |
| t0+51.4 s | ✅ 已开到 `dist=4.01 m`（真的在逼近目标）；看门狗判 `oscillation: 24 heading flips / 10s` → 第 1/3 次自愈 |
| t0+51.37 s | ❌ **位姿从 `(-9.48, -8.09)` 跳到 `(0.00, 0.00)`，`dist` 4.05 → 15.36 m** |
| t0+68.3 s | 自愈完成（361°/14.8 s）→ 回 NAVIGATE，`dist` 已经回不去了 |
| t0+82.3 s | 第 2/3 次自愈；位姿再次 `(-1.13,-1.28) → (0,0)` |
| t0+106.0 s | 操作员点「清空地图」（13964 cells）→ 又来一次零位姿 |
| t0+120.0 s | 第 3/3 次自愈 |
| t0+144.4 s | 停止录 bag1 |
| t1+0 s | bag2 开始，`dist` 已经从 14.95 m 起（位姿还是 0）|
| t1+58 / t1+94 s | 操作员再点 2 次「清空地图」|
| t1+151 s | `NAVIGATION FAILED: stuck: 0.38m in 10s (dist=15.01m)` |

---

## 2. 状态与指标总览（`data/csv/summary.md`）

| bag | 时长 | 状态占比 | dist 起→末 | valid_cells 中位 | cand 中位 | 里程计路径 | 门控末态 |
|---|---:|---|---:|---:|---:|---:|---|
| 122621 | 144.4 s | NAVIGATE 84 s / RECOVER 50 s / LOW_FORCE 10 s / STALLED 1 s | **4.01 → 15.26**（中间最低 4.01）| 21/120 | 6/24 | 17.29 m | ok（used 172 / rej 66 / jumps 20）|
| 122925 | 151.1 s | NAVIGATE 53 s / **LOW_FORCE 47 s** / RECOVER 44 s / STALLED 4 s / FAILED 3 s | 14.95 → 15.01（最低 12.85）| **10/120** | **1/24** | 16.55 m | ok（used 354 / rej 76 / jumps 30）|

`dist` 全程只有 21–25% 的帧在减小 —— 车在原地绕。

---

## 3. 根因①（P0，代码 bug）：清图把位姿清零，目标却不动

### 3.1 现象（可直接从 CSV 复现）

```
t=51.24  RECOVER  pose=(-9.481, -8.090)  dist= 4.051
t=51.37  RECOVER  pose=( 0.000,  0.000)  dist= 4.051   ← 第 1 帧还是旧 dist
t=51.40  RECOVER  pose=( 0.000,  0.000)  dist=15.358   ← 目标瞬间"飞走"了 11.3 m
```

`15.358 = hypot(-13.47, -7.38)` —— 正是 **位姿归零后到目标的距离**。
之后位姿再也没有回到过绝对位置，全程在 0 附近抖动（`h` 中位值同理）。

### 3.2 代码机理：`self.pose` 与 `self.map.pose` 是**同一个 ndarray**

`local_map.clear()`（`local_map.py:284`）做的是 **原地清零**：

```python
def clear(self) -> None:
    ...
    self.pose[:] = 0.0        # ← 原地写，不是重新绑定
    self.last_odom = None
```

而 `a3d_node.on_cloud()` 里：

```python
pose = self.map.pose.copy()          # :489 / :495
self.map.pose = pose                 # :500
...
self.pose = np.asarray(pose, dtype=float)   # :510  <<< asarray 不复制 → 两者同一个对象
```

于是 `self.pose is self.map.pose == True`。再看自愈（`a3d_node.py:960-965`）：

```python
if self.recover_clear_map and self.map is not None:
    cells = int((self.map.cnt > 0).sum())
    self.map.clear()                                    # :962 ← 先把 pose 清零了
    pose = np.array([float(self.pose[0]), float(self.pose[1]), 0.0,   # :963 ← 再读，已经是 0
                     self._current_yaw()])
    self.pose, self.map.pose = pose, pose.copy()        # :965
```

**读的顺序错了**：先 `clear()` 再读 `self.pose`，读到的一定是 `(0, 0)`。

最小复现（无需 ROS）：

```python
import numpy as np
class Map:
    def __init__(self): self.pose = np.zeros(4)
    def clear(self): self.pose[:] = 0.0
m = Map(); m.pose[:] = [-9.481, -8.09, 0, -2.4]
pose = m.pose.copy(); m.pose = pose
node_pose = np.asarray(pose, dtype=float)
print(node_pose is m.pose)         # True  ← 别名
m.clear()
print(np.array([node_pose[0], node_pose[1]]))   # [0. 0.]  ← 应该是 [-9.481 -8.09]
```

### 3.3 同一个坑还有第二条路径：PC「清空地图」按钮

`a3d_node._on_clear_map()`（`:773-777`）：

```python
self.map.clear()                                    # :773
pose = np.array([float(self.odom_xy[0]), float(self.odom_xy[1]),   # :775
                 0.0, self._current_yaw()])
self.pose = pose
self.map.pose = pose.copy()                         # :778
```

它用的是 `self.odom_xy` 而不是 `self.pose`。但 `on_odom()`（`:383-385`）是：

```python
def on_odom(self, msg):
    self.odom = msg
    if not self.use_odom_twist:      # ← 部署值就是 false
        return                       #    self.odom_xy 永远停在 zeros(2)
    self.odom_xy[0] += ...
```

**部署参数 `use_odom_twist: false` → `self.odom_xy` 恒为 `(0,0)`**，所以这个分支同样把位姿清成原点。
本轮 bag1 里 `t=106.0`（13964 cells 那次）走的就是这条路径。

### 3.4 后果链

1. 位姿被清零 → `dist` 跳成 `|goal|`；
2. 看门狗用 `self.pose` 算位移 → 位姿从一个错误基准继续走，"10 s 位移 < 0.5 m"很容易满足 → `stuck`；
3. 自愈 → 又清图 → 位姿又归零 → 死循环，`recover_max=3` 用完 → `NAVIGATION FAILED`；
4. **每点一次「清空地图」，目标点的语义就漂一次**（目标坐标是绝对米，位姿却回到了原点）。

### 3.5 更根本一点：**清图只该清"格子"，不该动"位姿"**

`icp_mode: none` 时 `local_map.register()` 直接返回传入的 pose，**不做任何扫描匹配**：

```python
if mode == 'none':
    self.stats = MapStats(cells=int((self.cnt > 0).sum()))
    return pose, self.stats          # local_map.py:122-125
```

也就是说这一步的位姿**完全来自 `/odom`**，local-map 只是个 2.5D 累加器。
那么"清空格子"和"位姿"本来就是两件互不相干的事 —— 清格子的时候把位姿清零是纯多余动作。

而且 `self.pose` 是「从 a3d_node 启动时刻起积分的 odom 增量」（map 系），
`goal` 却是 PC 用 GNSS 原点算出来的**绝对米**（odom 系）：
两者只有在「map 原点 == odom 原点」时才等价。目前是靠"每清一次图就把 map 原点挪到车当前位置"
强行对齐一次，所以清图次数一变，目标的实际位置就跟着漂。

**两种修法：**

**A. 最小改动（先上车验证）** —— 两条清图路径都改成"先取值再清图"，并断掉别名：

```python
# _start_recovery
px, py = float(self.pose[0]), float(self.pose[1])
self.map.clear()
pose = np.array([px, py, 0.0, self._current_yaw()])
self.pose, self.map.pose = pose, pose.copy()
self.map.last_odom = self._current_odom_xy()      # 注意：要用 odom 量，不能用 map 位姿

# _on_clear_map：把 odom_xy 换成 self.pose 的当前值，同上
```

**B. 结构性修法（推荐，中等改动）** —— `icp_mode: none` 时直接令
`self.pose = [odom_x, odom_y, 0, yaw]`（绝对 odom 位姿），map 系与 odom 系合一，
清图完全不影响位姿与目标。这样目标、看门狗、`goal_bearing` 全都落在同一个绝对坐标系里。
等以后开 `icp_mode: z`/`4dof` 或者接 FAST-LIO，再引入"map→odom"这样一个显式偏置量，
而不是让它隐式藏在"清图时清零"里。

另外 `self.pose = np.asarray(pose, dtype=float)`（`:510`）应改成 `np.array(pose, copy=True)`，
或在 `local_map.clear()` 里改成 `self.pose = np.zeros(4)`（重新绑定）—— **别名本身要根治**，
否则以后任何一处 `map.clear()` 都会静默改掉节点位姿。

---

## 4. 根因②（P0，实车链路）：启动 360° 自转第一段就被 `ERR` 打断

`lower.log`：

```
[INFO] lower ready: READY
[WARN] 检测到停机闩锁 → 停止底盘（闩锁在，所以自转暂缓）
[INFO] 停机闩锁已清除 → 可以继续运动
[INFO] startup spin: 360 deg in 90 deg chunks
[INFO] spin: L,90.0 (remaining 270.0 deg)
[WARN] lower reply: ERR            ← 只发了第一段
[INFO] startup spin done; A3D navigation may start
```

`lower_bridge._handle_reply()`（`:274-279`）把 `ERR` 当作终止：

```python
elif upper.startswith('ERR'):
    self.busy = False
    if self.spin_active:
        self.spin_active = False
        self._finish_spin()      # ← 直接宣布 done，只转了 0°
```

而 `a3d_node` 那边就变成（`a3d.log`）：

```
[WARN] startup spin timeout; proceeding without a full 360 map seed
```

→ **初始 360° 全景地图一张都没建**，开局就只有半张图。

> 与 11-29 的差异：那时是 `L,180` 回 `ERR`、`L,90` 正常，所以分块从 180° 改成 90°。
> 这次 **`L,90` 也回 ERR** 了 —— 说明下位机拒绝的不是"角度太大"，而是**角度类指令（`L/R`）整体被拒**，
> 或当时 STM32 还忙在 `S`/STOP 上（`S` 与 `L,90` 只隔 47 ms）。
> 注意恢复自转（`自愈完成：361°/12.8s（angle）`）走的是 `V,l,r` 直控路径，**是好的** ——
> 也就是说底盘能吃速度指令、吃不下角度指令。这一点必须先单独验证。

---

## 5. 根因③（算法层，与 11-29 同源未解）：地面按"环"采样，cell 大量空缺

| bag | `h==0` 的 cell 占比 | `valid_cells` 中位 | `cand` 中位 | `cand==0` 的帧占比 |
|---|---:|---:|---:|---:|
| 122621 | 71.8% | 21/120 | 6/24 | 7% |
| 122925 | 87.7% | 10/120 | 1/24 | **39%** |

- `flatness` 中位 **0.983**、低于 0.92 的帧 **0/55488** → **地形和门限完全没问题**（不是坡度误判）。
- 瓶颈依旧是 11-29 就定位的那条：195 mm 安装高 + ~1.9° 垂直间隔 → 地面成环（≈1.1/1.35/1.77/2.5/4.5 m），
  与 `cell_size=1.0 m` 同量级 → 大量 cell 落在两环之间 = 未观测。
- bag2 更差（`cand` 中位 1/24，39% 的帧一个可选方向都没有 → 47 s 的 `LOW_FORCE`）：
  因为**位姿从未回到绝对位置**，`goal_bearing`（`atan2(goal-pose) - yaw`）是错的，
  可选方向里没有"朝目标"的那一侧。

### 5.1 离线复算：把 24 个扇区逐个拆开（本目录新增证据）

用 `analysis/replay_eval.py` 把 bag 里的 `/a3d/ssmap`（map 系）按 `/a3d/status` 的 `x,y,yaw`
转回车体系、按 `a3d_voxel=0.20` 重采样，再喂回**部署版 `a3d_core.evaluate`**，
复算出的 `valid_cells` 与 bag 记录基本一致（例：离线 5/10/16/57/17/32/11 vs 记录 5/16/12/63/15/32/11），
说明这套离线复算可信。结果（bag1，40 个采样帧 × 24 扇区 = 960 个扇区样本）：

**截断位置分布**（`first_bad`，5 = 没被截断）：

| `first_bad` | 0 | 1 | 2 | 3 | 4 | 5（未截断）|
|---|---:|---:|---:|---:|---:|---:|
| 占比 | **34.2%** | 26.6% | 18.8% | 8.5% | 2.9% | **9.0%** |

⇒ **91% 的扇区被截断，其中 34% 在第 0 个 cell 就被截断 → 该扇区一个可用 cell 都没有 → `h=0`。**

**第 0 / 第 1 个 cell 为什么不可用**（每格 1104 个样本）：

| 原因 | cell 0 | cell 1 |
|---|---:|---:|
| `z 跨度 > max_cell_height_range(0.45 m)` → 判立面 | **174 (15.8%)** | **423 (38.3%)** |
| 坡度超出稳定域（`TI=0`）| 204 (18.5%) | 161 (14.6%) |
| 点数 < `min_points=6`（真正缺数据）| 122 (11.0%) | 83 (7.5%) |
| 正常可用 | 604 (54.7%) | 437 (39.6%) |

**三个结论（和 11-29 的推测不一样）：**

1. **DBSCAN 不是元凶**：`dbscan_wiped = 0`（没有一个扇区被聚类过滤清空），关掉 DBSCAN 后
   `valid_cells` 完全不变（24.2 → 24.2）。
2. **真正的大头是 `max_cell_height_range=0.45 m` 这条"立面判据"**：可用 cell 实测 pitch 中位 **-0.23°**
   （地面是平的），却有 38% 的 `cell 1` 因为 z 跨度 > 0.45 m 被判成"垂直面/障碍"。
   在 1 m 长、0.57 m 宽的格子里，只要混进路缘、草丛、车体反光或一两个跳点，整格作废，
   并且**连锁把该扇区更远的格全部截断**。
3. **点数不足只占 11%/7.5%** —— 地面按环采样确实存在，但它不是本轮的主因，
   主因是"把少量离群点放大成整格作废"。

### 5.2 离线扫参：哪个改动最有效（同样的 40 帧）

| 变体 | `valid_cells` 均值 | `candidates` 均值 | 有可行驶方向的帧 |
|---|---:|---:|---:|
| **部署值**（`h` 需 `n_usable>=2`，`min_path_cells=2`）| 24.2 | 7.4 | 91% |
| **`h` 改成 `n_usable>=1`** | 24.2 | **13.6** | **100%** |
| `h` 需 ≥1 + `min_path_cells=1` | 24.2 | 13.6 | 100% |
| 上面 + `max_cell_height_range=1.0` | **29.7** | **15.1** | 100% |
| 上面 + `cell_size=0.5`（M=10）| 24.5 | 10.3 | 100% |
| `cell_size=2.0`（M=3）| 11.5 | 1.3 | 9%（更差，与 11-29 结论一致）|

**单独一行代码就能把候选方向从 7.4 个翻到 13.6 个**：`a3d_core.py:498`

```python
h = np.where(n_usable >= 2,                                    # ← 改成 >= 1
             (ti * usable).sum(axis=1) / np.maximum(n_usable, 1), 0.0)
```

现在的语义是"只观测到 1 个 cell 的扇区直接算 0 分"，于是这类扇区既进不了 `candidates`
（`min_path_cells=2`）也拿不到 `v_ratio`。而实测 34% 的扇区恰好只剩 0–1 个可用 cell。
两项一起放宽（`n_usable>=1` + `min_path_cells=1`）后，`cand` 翻倍、"无路可走"的帧从 9% 降到 0%。

> ⚠ 这是**算法语义改动**，不是纯调参：它等于承认"只看到一个格子也算看见路"。
> 在安全上要配合"最近 cell 必须可用"（`require_near_cell=true`）来兜底，
> 否则可能出现"远处有 1 个格子、近处全未知"就被选中。这条需要和作者确认口径后再改。

### 5.3 另一条可行方向：`max_cell_height_range` 改为"分位数"而不是"极差"

`zk.max() - zk.min()` 是极差统计量，对单个跳点极端敏感。改成
`np.percentile(z, 90) - np.percentile(z, 10) > 0.45`（或先做一次和 `med±0.35` 相同的粗剔再算）
就能保留"立面"语义而免疫离群点。离线实测把 `valid_cells` 从 24.2 提到 29.7（阈值放宽到 1.0 m 时的效果），
用分位数能拿到同样的收益而不放宽真实阈值。

**这一条是自愈逻辑天然补不回来的**，需要 11-29 报告里的 P0-3（融合地图径向补洞）。

---

## 6. 复核：11-29 的三个修复都**确实生效了**

| 11-29 的修复 | 本轮证据 | 结论 |
|---|---|---|
| `yaw_source: auto` 退回 `/odom` | `a3d/status.yaw` 与 `/odom` yaw 逐帧同值（如 t=0.1：-2.00 rad vs -114.1° = 同一角度）| ✅ 起作用，**不是**本轮的问题 |
| GNSS 门控换新息 + 重锚 | `gnss.state=ok` 占满两段；`used` 持续增长（172→354）；`reanchors` 2→3 次；`hdop` 0.7–1.0 | ✅ 起作用 |
| 看门狗改可自愈 | 两段共 6 次 `RECOVER`，每次都有 `自愈完成 360°/12.5–15.7 s`（不再 `0°/45s timeout`）| ✅ 起作用（但被根因①拖死）|

---

## 7. 另一个需要标定的量：`/odom` 走过的距离偏大

| bag | GNSS 航迹长 | `/odom` 航迹长 | 比值 |
|---|---:|---:|---:|
| 122621 | 9.15 m | 17.29 m | **1.89×** |
| 122925 | 5.00 m | 16.55 m | **3.31×** |

`a3d_odom` 用的是**指令速度**（`cmd_src=setpoint`，144/144 帧），所以这个比值 ≈
「指令速度 / 实际地速」。GNSS 1 Hz 采样会低估航迹长，但 2–3 倍不是采样能解释的。
两种可能，需要现场一次性标定：

1. 底盘实际地速只有指令的一半左右（`v_max=0.28` 时实测 ~0.13 m/s），
   或 `wheel_r=0.025 / gauge=0.150` 与真实轮径/轨距不符；
2. 原地打转（两段分别累计 **2033°** 和 **1495°** 的 yaw 变化）期间的弧长被算进了位移。

第 2 条不影响直线导航，第 1 条会同时坑「到达判定」「看门狗位移」和 GNSS 航向定标。

---

## 8. 建议的修复优先级

| # | 内容 | 类型 | 影响 |
|---|---|---|---|
| **P0-1** | `_start_recovery` / `_on_clear_map` 先取位姿再 `map.clear()`；根治 `self.pose is self.map.pose` 别名 | 代码（2 处 + 1 处绑定）| **直接决定本轮"跑一段就再也不靠近目标"** |
| **P0-2** | `h` 的 `n_usable>=2` 放宽到 `>=1`（配合 `min_path_cells`）；`max_cell_height_range` 的极差判据改成分位数 | 算法（1–2 行）| 候选方向 7.4→13.6/24，"无路可走"帧 9%→0%（离线已验证）|
| **P0-3** | 单独验证 `L,90` 为什么回 `ERR`；`ERR` 不再直接 `_finish_spin()`（改成重试 / 退回 `V,l,r` 直控转一圈）| 代码 + 下位机 | 恢复初始 360° 全景 |
| P1-1 | 清图不应改动位姿（结构性修法 B：`icp_mode: none` 时 `self.pose` 直接用绝对 odom 位姿），让目标/看门狗/`goal_bearing` 同系 | 代码 | 见 §3.5 |
| P1-2 | 标定底盘地速（指令 vs GNSS 实测），修 `wheel_r/gauge` | 标定 | 到达判定 / 看门狗 / 航向定标 |
| P1-3 | `icp_mode: none → z`（把 z 基准钉在实测地面）| 参数 | 跨坡不整体抬升 |
| P2-1 | 融合地图径向补洞（"两侧已观测、中间空缺"的格子插值）| 算法 | 进一步压低环量化影响 |
| P2-2 | 雷达 5° 前倾改水平安装 | 硬件 | 后半球 1–5 m 地面盲区消失 |
| P2-3 | `on_goal` 去重（目标未变就不重置 `theta_filt`/看门狗计时器）| 代码 | 现在每收到一条 `/goal_pose` 就把 LPF 与看门狗全部复位；web_ui 一次点击连发 5 条 |

> **P0-2 的口径需要作者确认**：放宽到 `n_usable>=1` 等于承认"只看见 1 个格子也算看见路"。
> 安全上应配合 `require_near_cell=true`（最近 cell 必须可用）兜底，
> 否则会出现"近处全未知、远处有 1 格"也被选中。

---

## 9. 复现方式

```bash
source /opt/ros/humble/setup.bash        # 只读 bag，不需要雷达、不动车

# ① 导出诊断 CSV（点云只留统计量）
python3 analysis/export_csv.py <bags_root> data/csv
python3 analysis/summarize_bags.py data/csv data/csv/

# ② 把 /a3d/ssmap 转回车体系，喂回部署版 a3d_core.evaluate（复算 valid_cells）
python3 analysis/replay_eval.py <bag_0.db3>

# ③ 拆开 24 个扇区，统计"为什么被截断"
python3 analysis/diag_truncation.py <bag_0.db3>

# ④ 扫参 / 扫算法变体（h 门限、max_cell_height_range、cell_size …）
python3 analysis/sweep_params.py    <bag_0.db3>
python3 analysis/sweep_variants.py  <bag_0.db3>

# ⑤ 只看"位姿被清零"的那一刻
python3 - <<'EOF'
import csv
rows = list(csv.DictReader(open('data/csv/a3d_20261130_122621_status.csv')))
for r in rows:
    if 51.0 <= float(r['t']) <= 51.6:
        print(r['t'], r['state'], r['x'], r['y'], r['dist'])
EOF
```
