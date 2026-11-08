# 行走策略对比：小步动作 vs V 直控

同一 6 m 场景、同一 A3D 参数（N=24、r_max=6 m、sigmoid λ、v_max=0.28），
仅改变下位机执行方式：

- `actions`：`F/L/R` 小步动作，DONE 驱动；
- `direct`：`V,<l>,<r>` 左右履带 rps，30 Hz 连续下发。

![smoothness](smoothness.png)

| 指标 | actions | direct |
| --- | ---: | ---: |
| 完成时间 | 81.2 s | **42.1 s** |
| 路径长度 | 6.22 m | 6.49 m |
| 终点误差 | 0.80 m | **0.44 m** |
| 平均速度 | 0.085 m/s | 0.082 m/s |
| 速度标准差 | 0.079 m/s | **0.068 m/s** |
| 加速度 RMS | **0.052 m/s²** | 0.077 m/s² |
| Jerk RMS | **0.39 m/s³** | 0.82 m/s³ |
| 偏航角速度 RMS | **2.8 °/s** | 8.6 °/s |
| 偏航角加速度 RMS | **14.6 °/s²** | 17.7 °/s² |

**结论**：按平顺性 actions 更优；但用户指定 Gazebo 仿真**优先 direct V**，
`control_mode` 默认已改 direct。actions 保留为平顺性备选。

> 说明：actions 的低 yaw rate 有一部分来自平均速度较低（0.085 m/s），但按
> “单位时间角速度/Jerk”比较仍更平滑；direct 的速度标准差略低，但纵向冲击和
> 偏航抖动更大。若论文更看重通过时间，可反过来选 direct 并加输出低通/加速度限幅。
