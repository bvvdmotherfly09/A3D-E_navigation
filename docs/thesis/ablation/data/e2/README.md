# E2 其余三类陷阱：A3D vs A3D-E V1.2

> 三类场景各跑 A3D 与 A3D-E V1.2（侧向 + 切向 + 相位 30° + 目标扇区自由），
> 参数同 V1.2：真值里程计 `/odom_true`、20/12/10、SSLAM 距离窗口 10 m、
> `max_escape_time=300 s`。数据在 `data/e2/<场景>/<algo>.{csv,log}`，
> 图在 `figures/e2/<场景>/`。

## 1. 结果

| 场景 | A3D | A3D-E V1.2 | 说明 |
| --- | --- | --- | --- |
| **concave_32**（凹形，goal 32） | 12.1 m / **20.47 m FAILED** | 63.0 m / **0.33 m ARRIVED** | 3 个链点、相位 42.2° |
| **slalom_28**（S 弯窄通道） | 30.4 m / **0.36 m ARRIVED** | 43.5 m / **16.59 m STALLED** | **D4 误触发，回归** |
| **occlusion_22**（矮墙 + 浅台阶） | 21.8 m / 0.31 m ARRIVED | 21.8 m / 0.28 m ARRIVED | 未触发 ESCAPE，二者等价 |

## 2. 关键发现

### 2.1 concave_32：V1.2 在更远目标上仍成立

A3D 在 x≈11.7 m 卡死（FAILED，20.47 m）；A3D-E 从右侧链到
(7.50, 13.50)、(11.10, 19.95)，相位 42.2° 且目标扇区 free 后恢复，
绕过脊线到 (31.8, 0.26)，**0.328 m 到达**（386.5 s 首次 ≤0.5 m）。

### 2.2 slalom_28：D4 误触发导致回归（需修）

- A3D 在 S 弯中 **正常到达**（0.36 m，195.7 s）；A3D-E 在 76 s 于第一个弯道
  触发 **D4**（前向 h<0.15 且 v_R<0.5 持续 2 s）→ ESCAPE → 虚拟点
  (10.95,−6.75) → 同侧无下一个候选 → 300 s ABORT（最终 16.59 m）；
- 根因：D4 只看“前向塌缩 + 速度低”，没有看“是否真的没有进展”；S 弯中 A3D
  正在转弯、`best_dist` 仍在改善，却被判为死锁；
- 修复方向：给 D4 加与 D3 相同的进展门控（例如 `best_dist` 连续 10–15 s
  无改善才允许 D4），或把 D4 的持续时间加长到 5 s；修完需重跑 slalom/valley
  确认不回归。

### 2.3 occlusion_22：无逃逸、无退化

矮墙 + 0.15 m 浅台阶场景中 A3D 直接通过（0.31 m），A3D-E 未触发 ESCAPE，
轨迹与 A3D 相同（21.8 m，0.28 m），说明感知边界型场景下扩展层不引入额外风险。

## 3. 论文支撑图

| 图 | 文件 |
| --- | --- |
| 三场景轨迹对比 + 结果表 | `figures/e2/{concave_32,slalom_28,occlusion_22}/comparison.png` |
| 3D 路径（concave/slalom） | `figures/e2/<场景>/path3d_{a3d,a3de}.png` |
| TFSH/TFSF 热力图 + 极坐标 | `figures/e2/<场景>/tfsf_{a3d,a3de}.png` |
| SSLAM（单帧 vs 融合） | `figures/e2/<场景>/slam_{a3d,a3de}.png` |
| CELL 吸引力 λ·TI | `figures/e2/<场景>/cell_{a3d,a3de}.png` |
| 虚拟点极坐标（A3D-E） | `figures/e2/{concave_32,slalom_28}/virtual_a3de.png` |

![concave_32](../../figures/e2/concave_32/comparison.png)

![slalom_28](../../figures/e2/slalom_28/comparison.png)

![slalom virtual](../../figures/e2/slalom_28/virtual_a3de.png)

## 4. 复现

```bash
cd ugv_tracked_sim
source install/setup.bash
bash docs/thesis/ablation/run_e2_traps.sh
MPLCONFIGDIR=$PWD/.mplconfig python3 docs/thesis/ablation/make_e2_vis.py
```

## 5. 结论与下一步

- V1.2 在凹形（26/32）上稳定成功，在感知边界型场景不引入退化；
- **振荡/窄通道型（S 弯）暴露了 D4 的误触发**：需要在 D4 上加进展门控后再验证；
- 下一步：修 D4 → 重跑 slalom_28、valley_32，确认 A3D-E 不低于 A3D；
  再把四类陷阱的 A3D/A3D-E 表汇总进论文主表。
