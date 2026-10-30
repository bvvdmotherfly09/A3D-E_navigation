# M1/M2 双电机驱动代码分析（差速履带底盘）

> 厂家代码阅读结论。M1/M2 是板上两个 6pin 编码电机接口（GND/A/B/VCC/M+/M-），
> 本工程用 `motors[0]`（M1）和 `motors[1]`（M2）组成双电机差速履带底盘（`CHASSIS_TYPE_TANKBLACK`）。
> 所有行号基于当前工作区（2026-10-30）。

---

## 0. 结论速览

| 项目 | 结论 |
|---|---|
| M1 接口 | 电机驱动：TIM1_CH3(PE13) / TIM1_CH4(PE14) 两路 PWM；编码器：TIM5_CH1(PA0) / CH2(PA1) |
| M2 接口 | 电机驱动：TIM1_CH1(PE9) / TIM1_CH2(PE11) 两路 PWM；编码器：TIM2_CH1(PA15) / CH2(PB3) |
| 驱动芯片 | 板上四路电机驱动使用 **YX4055(A)M**（Hiwonder 资料），MCU 只输出 2 路 PWM/电机 + 读 A/B 编码器 |
| PWM 频率 | TIM1：PSC=839、ARR=999 → **200 Hz**，比较值 0~1000（0~100%） |
| 测速/闭环节拍 | TIM7：PSC=83、ARR=9999 → **100 Hz（10 ms）**，在中断里对 4 路电机做 `encoder_update` + PID |
| 控制方式 | 速度闭环：目标 rps → PID → 增量 PWM；底盘层做差速分解，`tankblack` 里左电机取反、右电机不取反 |
| 接口定义 | 6pin：`GND, A, B, VCC, M+, M-`；VCC/GND 是编码器霍尔电源，M+/M- 是电机功率输出（经驱动芯片） |

---

## 1. 硬件接口与 MCU 引脚对应

### 1.1 6pin 编码电机接口定义（厂家资料）

| 引脚 | 含义 |
|---|---|
| GND | 霍尔编码器电源负极 |
| A | 编码器 A 相脉冲 |
| B | 编码器 B 相脉冲 |
| VCC | 霍尔编码器电源正（3.3 V 或 5 V，随主控供电） |
| M+ | 电机正极（接驱动芯片输出） |
| M- | 电机负极（接驱动芯片输出） |

> 顺时针转时 A 相领先 B 相；逆时针时 B 领先 A（A/B 接反会导致测速符号相反，闭环会变成正反馈）。

### 1.2 四路电机在代码里的映射（M1/M2 在本工程生效）

| 端口 | `motors[]` | PWM 两路 | 编码器定时器/引脚 | 代码 |
|---|---|---|---|---|
| **M1** | `motors[0]` | TIM1_CH3=PE13、TIM1_CH4=PE14 | TIM5：PA0=CH1、PA1=CH2 | `motor1_set_pulse()` |
| **M2** | `motors[1]` | TIM1_CH1=PE9、TIM1_CH2=PE11 | TIM2：PA15=CH1、PB3=CH2 | `motor2_set_pulse()` |
| M3 | `motors[2]` | TIM9_CH1=PE5、TIM9_CH2=PE6 | TIM4：PB6=CH1、PB7=CH2 | `motor3_set_pulse()` |
| M4 | `motors[3]` | TIM10_CH1=PB8、TIM11_CH1=PB9 | TIM3：PB4=CH1、PB5=CH2 | `motor4_set_pulse()` |

依据：
- `Hiwonder/Portings/motor_porting.c:57-111`（`motors_init()` 里按“马达1/2/3/4”绑定定时器）
- `Hiwonder/Portings/motor_porting.c:123-154`（M1/M2 的 `set_pulse` 实现）
- `Core/Src/tim.c:754-757`（TIM1 CH1~CH4 = PE9/PE11/PE13/PE14）
- `Core/Src/tim.c:649-650`、`728-729`（TIM2/TIM5 编码器引脚）

> 说明：M1/M2 对应 `motors[0]/motors[1]` 是依据代码里“马达 1/2”的顺序与 Hiwonder 的 M1~M4 编号；
> 若需要 100% 确认，可用状态屏做验证：**用手转左轮/右轮，看屏上“电机左/电机右 编码”哪一路在变**，
> 或断开电机用示波器看 PE13/PE14（M1）与 PE9/PE11（M2）是否有 200 Hz PWM。

---

## 2. 初始化流程

```
main()                            Core/Src/main.c
 ├─ MX_GPIO_Init / MX_DMA_Init
 ├─ MX_TIM1_Init / MX_TIM2_Init / MX_TIM3/4/5/7/9/10/11/12/13_Init
 ├─ MX_USARTx / SPI2 / I2C2 / ADC1 ...
 ├─ MX_NVIC_Init                 （TIM2/3/4/5/7 等中断优先级 5）
 └─ osKernelStart()
      └─ app_task_entry()        Hiwonder/System/app.c:38
           ├─ motors_init()      Hiwonder/Portings/motor_porting.c:43
           ├─ chassis_init()     Hiwonder/Portings/chassis_porting.c:55
           ├─ set_chassis_type(CHASSIS_TYPE_TANKBLACK)   app.c:76
           └─ 循环从 moving_ctrl_queue 取字符 → tankblack_control()   app.c:79-96
```

`motors_init()` 对 M1/M2 做的关键动作（`motor_porting.c:57-82`）：

1. 为 4 个 `EncoderMotorObjectTypeDef` 分配内存（CCM）、填默认参数；
2. `motors[0]->set_pulse = motor1_set_pulse;`，使能 TIM1 计数器与 MOE（高级定时器主输出使能）；
3. 编码器：`__HAL_TIM_SET_COUNTER(&htim5,0)` → 清/使能更新中断 → `HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL)`；
4. M2 同理：`motor2_set_pulse` + TIM2 编码器；
5. 最后启动 TIM7（10 ms 控制节拍）。

> `MX_TIM1_Init()` 里已配置 4 个 PWM 通道，但**输出使能（MOE）在 `motors_init()` 里才打开**；
> 如果自己写初始化流程，别漏了 `__HAL_TIM_ENABLE(&htim1)` 和 `__HAL_TIM_MOE_ENABLE(&htim1)`。

---

## 3. 电机 PWM：200 Hz、双通道“符号-幅值”驱动

### 3.1 定时器参数

`Core/Src/tim.c:40-120`（TIM1，APB2 定时器时钟 168 MHz）：

```c
htim1.Init.Prescaler = 839;   // 168MHz / (839+1) = 200 kHz 计数
htim1.Init.Period    = 999;   // 200 kHz / (999+1) = 200 Hz PWM
// CH1~CH4: PWM1 模式、初始 Pulse=0、高电平有效
```

所以：**PWM 频率 200 Hz，比较值范围 0~1000（0~100% 占空比，分辨率 0.1%）**。
每个电机用两路 PWM：一路给占空比，另一路固定 0，靠“哪一路有 PWM”决定正反转（H 桥 IN1/IN2 控制方式）。

### 3.2 M1/M2 的方向逻辑

`motor_porting.c:123-154`：

| 目标速度 `speed` | M1（TIM1 CH3/CH4） | M2（TIM1 CH1/CH2） |
|---|---|---|
| `> 0` | CH3=0，CH4=speed | CH1=0，CH2=speed |
| `< 0` | CH4=0，CH3=-speed | CH2=0，CH1=-speed |
| `= 0` | CH3=CH4=0 | CH1=CH2=0 |

每次 `set_pulse()` 都调用 `HAL_TIM_PWM_Start()` 使能对应通道（TIM1 是高级定时器，需要 MOE 已使能）。

> `speed` 来自 PID 输出 + 当前 PWM 的累加值，限幅在 **±1000**（`encoder_motor.c:53-54`）。

### 3.3 板上驱动链路

```
MCU TIM1_CHx PWM ──> YX4055(A)M 驱动芯片 ──> M1/M2 的 M+ / M- ──> 电机
MCU TIM5/TIM2 编码器 <── A/B 相 ──> 电机尾部霍尔编码器（VCC/GND 供电）
```

- 电机功率来自驱动芯片（板上电机电源开关 + 1500 mA 保险丝，见 Hiwonder 使用说明）；
- `MOTOR_ENABLE`(PD3) 在本工程里被配置为**输入**（`Core/Src/gpio.c`），代码没有驱动它，
  应该只是硬件上的电机电源/使能状态检测脚，软件未参与控制。

---

## 4. 编码器读取与测速

### 4.1 编码器定时器配置

`Core/Src/tim.c:122-164`（TIM2）、`254-296`（TIM5）：

```c
htim2.Init.Prescaler = 0;
htim2.Init.Period    = 60000;      // 计数到 60000 产生更新（溢出）中断
sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;  // A/B 双相、双边沿 → 4 倍频
```

M1 编码器 = TIM5（PA0/PA1），M2 编码器 = TIM2（PA15/PB3）。
注意 TIM2/TIM5 本身是 32 位定时器，这里故意把 ARR 设为 60000，让溢出周期和 16 位定时器一致，
方便统一用 `overflow_num * 60000` 计算总计数。

### 4.2 溢出计数（中断里）

`Core/Src/stm32f4xx_it.c`：

- TIM5_IRQHandler（M1 编码器，`:471`）：更新中断里判断计数方向
  `__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim5)` → `--motors[0]->overflow_num`，否则 `++`；
- TIM2_IRQHandler（M2 编码器，`:286`）：同上，操作 `motors[1]`；
- TIM4/TIM3 分别对应 motors[2]/motors[3]。

### 4.3 10 ms 周期里的测速

`stm32f4xx_it.c:506-524`（TIM7 中断，10 ms 一次）：

```c
encoder_update(motors[0], 0.01, __HAL_TIM_GET_COUNTER(&htim5));  // M1
encoder_update(motors[1], 0.01, __HAL_TIM_GET_COUNTER(&htim2));  // M2
encoder_update(motors[2], 0.01, __HAL_TIM_GET_COUNTER(&htim4));
encoder_update(motors[3], 0.01, __HAL_TIM_GET_COUNTER(&htim3));
for (i=0..3) encoder_motor_control(motors[i], 0.01);             // PID + PWM
```

`Hiwonder/Peripherals/encoder_motor.c:25-37`：

```c
counter = counter + overflow_num * ticks_overflow;      // 总计数（ticks_overflow=60000）
current_position = counter / ticks_per_circle * 360;    // 角度（度）
delta_count = counter - self->counter;                  // 本周期增量
self->counter = counter;
self->tps = delta_count / period * 0.9f + self->tps * 0.1f;  // 一阶低通滤波
self->rps = self->tps / ticks_per_circle;                    // 转/秒
```

`ticks_per_circle` 在 `motors_param.h` 里按电机型号配置；本项目 `TANKBLACK` 用 **JGB37**：
**1980 计数/输出轴圈**（11 PPR × 4 倍频 × 45 减速比），转速上限 3.0 rps。

---

## 5. 速度 PID 与 PWM 输出

### 5.1 PID 实现（`Hiwonder/Misc/pid.c:15-26`）

```c
err        = set_point - actual;                       // 目标 - 实测（rps）
integral   = err * time_delta;                         // 注意：只是一步误差，没有累加
derivative = (err - 2*previous_1_err + previous_0_err) / time_delta;
output = kp*err + ki*integral + kd*derivative;
previous_1_err = previous_0_err; previous_0_err = err;
```

> 特点：这是“位置式 P + 一步 I + 二阶差分 D”，**没有积分累加器**；
> 积分项实际随误差瞬时变化，长时间运行的稳态误差要靠 Ki 与机械特性凑。

### 5.2 输出到 PWM（`encoder_motor.c:46-60`）

```c
pid_controller_update(&self->pid_controller, self->rps, period);
pulse = self->current_pulse + self->pid_controller.output;  // 增量式叠加
pulse = clamp(pulse, -1000, 1000);
self->set_pulse(self, pulse);        // 调 M1/M2 的 set_pulse → 改 TIM1 比较值
self->current_pulse = pulse;
```

也就是：**PID 输出不是直接给占空比，而是作为“增量”加到当前 PWM 上**；
`current_pulse` 是上一次的 PWM 值。这样相当于带积分性质的增量控制。

### 5.3 JGB37 参数（`Hiwonder/Portings/motors_param.h:24-28`）

```c
#define MOTOR_JGB37_TICKS_PER_CIRCLE 1980.0f
#define MOTOR_JGB37_PID_KP  40.0f
#define MOTOR_JGB37_PID_KI  2.0f
#define MOTOR_JGB37_PID_KD  2.0f
#define MOTOR_JGB37_RPS_LIMIT 3.0f
```

由 `chassis_porting.c:128-133` 的 `set_chassis_type(CHASSIS_TYPE_TANKBLACK)` 把 4 个电机都设为 JGB37。

---

## 6. 差速底盘：从线速度/角速度到左右轮 rps

### 6.1 差速运动学（`Hiwonder/Chassis/differential_chassis.c:6-20`）

```c
rps = v / (π * wheel_diameter) * correction_factor;      // 线速度 → 转/秒
v_l = vx - angular_rate * shaft_length / 2;             // 左轮线速度
v_r = vx + angular_rate * shaft_length / 2;             // 右轮线速度
rps_l = linear_speed_to_rps(v_l);
rps_r = linear_speed_to_rps(v_r);
self->set_motors(self, rps_l, rps_r);
```

### 6.2 TANKBLACK 的左右电机映射（`chassis_porting.c:25-29`）

```c
static void tankblack_set_motors(void* self, float rps_l, float rps_r)
{
    encoder_motor_set_speed(motors[0], -rps_l);   // M1 = 左轮，取反
    encoder_motor_set_speed(motors[1], rps_r);    // M2 = 右轮
}
```

> **注意取反**：左电机命令取负，说明厂家履带底盘的左电机安装方向（或 A/B 相序）与右电机相反。
> 如果你自己的车左右电机同向安装，这行可能需要改成 `+rps_l`；反之如果上电就“原地打转/飞车”，
> 多半是 A/B 相接反导致测速符号反了（闭环变正反馈），交换 A/B 或电机两根线即可。
>
> **实测确认（2026-10-30）**：用户手转/驱动验证，前进时**左电机编码递减、右电机编码递增**，
> 与上面 `motors[0] ← -rps_l` 的约定一致 → 当前左右映射和符号逻辑正确，不需要改。

### 6.3 底盘参数（`Hiwonder/Chassis/chassis.h`）

```c
TANKBLACK_WHEEL_DIAMETER     50.0  // mm，轮半径 2.5 cm（2026-10-30 按实测修改）
TANKBLACK_SHAFT_LENGTH       150.0 // mm，两条履带中心距 15 cm（实测修改）
TANKBLACK_CORRECITION_FACTOR 1.0
```

> 2026-10-30 已修正：`chassis_porting.c:64-69` 里 `tank_black` 原来误用了 `JETTANK_*`
> （54 mm/203.8 mm），现已改用 `TANKBLACK_*` 并修正 `base.chassis_type`。
> 本车实际几何：轮径 50 mm、履带中心距 150 mm（外宽 190、内侧间距 110、单条履带宽 40、接地长 130）。

---

## 7. 控制入口：谁在调用电机

### 7.1 本工程当前的控制路径（遥控演示）

```
PS2/游戏手柄(USB HID) / 蓝牙(UART2, 9600)
   └─ 字符 'A'..'I' / 'J'..'q' → moving_ctrl_queue
        └─ app.c: app_task_entry() 取队列（100 ms 超时则停车）
             └─ tankblack_control(msg)      app.c:104
                  ├─ chassis->set_velocity(chassis, vx, 0, 0)      前进/后退
                  ├─ chassis->set_velocity_radius(..., r, insitu)  转弯
                  └─ chassis->stop(chassis)
```

`tankblack_control()` 里默认速度 `speed = 300.0f`（mm/s），范围 50~450；
`A/E` 前后、`C/G` 原地转（半径 150 mm）、`B/D/F/H` 半径 300 mm 的弧线、`I` 停、`j/n` 加减速。

### 7.2 上位机 ROS 协议控制（代码已写，但未注册）

`Hiwonder/System/packet_handle.c:338-372` 的 `packet_motor_handle()` 支持直接设置电机 PID 目标：

| cmd | 结构 | 含义 |
|---|---|---|
| 0 | `cmd, motor_id, float speed` | 单电机速度（直接写 `pid_controller.set_point`，单位 rps） |
| 1 | `cmd, motor_num, {motor_id, speed}...` | 多电机速度 |
| 2 | `cmd, motor_id` | 单电机停 |
| 3 | `cmd, motor_mask` | 按掩码停（bit0~3 对应 motors[0..3]） |

但 `packet_handle_init()`（`:375-382`）在本工程里**没有调用**，所以串口3收到的这些帧不会生效；
若要上位机控车，需要在 `app_task_entry` 或 `main` 里补上 `packet_handle_init();`。

> 注意：`packet_motor_handle` 直接写 `set_point`，**没有调用 `encoder_motor_set_speed()` 做 rps 限幅**。

### 7.3 直接控制两个电机的写法

如果自己写控制（在 `motors_init()` 之后）：

```c
/* 目标转速，单位 rps；正负决定转向（以实测 rps 符号为准） */
encoder_motor_set_speed(motors[0], 1.0f);   /* M1 */
encoder_motor_set_speed(motors[1], 1.0f);   /* M2 */

/* 停车 */
encoder_motor_set_speed(motors[0], 0.0f);
encoder_motor_set_speed(motors[1], 0.0f);
```

剩下的事由 TIM7 的 10 ms 中断自动完成：测速 → PID → 改 PWM。
更推荐用底盘对象（会自动做差速分解和左右取反）：

```c
chassis->set_velocity(chassis, 300.0f, 0, 0);   /* 前进 300 mm/s */
chassis->set_velocity(chassis, 0, 0, 1.0f);     /* 原地转 1 rad/s */
chassis->stop(chassis);
```

---

## 8. 时序与中断关系

| 事件 | 频率 | 内容 |
|---|---|---|
| TIM1 更新 | 200 Hz | PWM 周期 |
| TIM5/TIM2 更新 | 计数溢出时 | M1/M2 编码器溢出计数（`overflow_num ±1`） |
| TIM7 更新 | 100 Hz（10 ms） | 4 路 `encoder_update` + `encoder_motor_control`（PID） |
| TIM3/TIM4 更新 | 计数溢出时 | M4/M3 编码器溢出计数 |
| USB HID / 蓝牙 / 队列 | 事件驱动 | 生成运动指令字符 |

中断优先级统一 5（`Core/Src/main.c:233-298`），HAL 时基 TIM14 为 0；
TIM7 中断里直接调用 HAL 改比较值，临界区很短。

---

## 9. 代码里的“坑”与注意事项

1. **TIM7 中断里有 `printf`**：`encoder_motor.c:56` 在 PWM≠0 时打印 `pulse:%f`，
   而 printf 阻塞式走 USART1@115200；每 10 ms 打印两个电机，会明显拉长中断、影响 PID 与显示刷新。
   **要做电机调试/正式跑车，先把这行注释掉。**
2. ~~**`tank_black` 参数误用 JETTANK**~~ 已在 2026-10-30 修正为 50 mm / 150 mm（`chassis.h`、`chassis_porting.c`）。
3. **`motor_porting.c:111` 电机4 编码器笔误**：`HAL_TIM_Encoder_Start(&htim4, ...)` 应为 `&htim3`（只影响 M4，不影响 M1/M2）。
4. **PID 没有积分累加**，长时间跑可能有稳态误差；需要更稳可自行加积分项或改用增量式 PI。
5. **A/B 相序/电机极性**：若上电后电机猛转（正反馈），交换编码器 A/B 或电机 M+/M-；
   若前进时左右轮反向，检查 `tankblack_set_motors()` 里左轮的负号。
6. **`MOTOR_ENABLE`(PD3)** 是输入，代码未使用；若硬件需要软件使能，要另外处理。
7. **M1/M2 与 motors[0]/[1] 的对应关系**建议实测确认（见第 1.2 节末尾）。

---

## 10. 相关文件索引

| 文件 | 作用 |
|---|---|
| `Core/Src/main.c:127-150` | 外设初始化（TIM1/2/5/7 等） |
| `Core/Src/tim.c:40-164, 254-329` | TIM1 PWM、TIM2/TIM5 编码器、TIM7 10 ms 节拍配置 |
| `Core/Src/stm32f4xx_it.c:286-348, 471-524` | 编码器溢出中断、TIM7 速度环中断 |
| `Hiwonder/Portings/motor_porting.c:43-194` | 电机初始化、M1~M4 的 `set_pulse`（PWM 方向逻辑） |
| `Hiwonder/Peripherals/encoder_motor.c:25-102` | 测速、PID 调用、PWM 限幅、目标速度限幅 |
| `Hiwonder/Misc/pid.c:15-37` | PID 实现 |
| `Hiwonder/Portings/motors_param.h` | 各电机型号的 ticks/圈、PID、rps 上限 |
| `Hiwonder/Portings/chassis_porting.c:25-29, 64-69, 128-133` | TANKBLACK 左右电机映射与底盘参数 |
| `Hiwonder/Chassis/differential_chassis.c` | 差速运动学 |
| `Hiwonder/System/app.c:38-271` | 任务入口、遥控字符到运动的映射 |
| `Hiwonder/System/packet_handle.c:338-382` | ROS 串口协议电机控制（当前未注册） |
| `Core/Inc/main.h:61-121` | 引脚宏定义 |
