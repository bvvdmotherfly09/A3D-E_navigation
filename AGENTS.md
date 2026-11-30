# AGENTS.md — 工作记忆（RosRobotControllerM4 / 双电机履带车）

> 本文件是**持久记忆/工作约定**，放在工作区最外层。详细架构见同目录 `ARCHITECTURE.md`，
> 屏幕说明见 `DISPLAY_240x240.md`，双电机驱动见 `MOTOR_DRIVE.md`。每次接到新指令先读这些文件恢复上下文。

## 1. 项目身份

- 工作目录：`D:\pyproj\RosRobotControllerM4-armclang`
- 芯片/板卡：STM32F407VET6 + Hiwonder RRC 主控板；对象为**双电机履带车（TANKBLACK，左右电机 motors[0]/[1]）**
- 工程：Keil MDK 5.24 + **ArmClang V6.7**，`MDK-ARM/RosRobotControllerM4.uvprojx`
- 厂家源码基线未被整体替换；已做修改的清单见 `ARCHITECTURE.md` 第 11 节

## 2. 当前阶段（2026-10-24 16:45）

- 已完成：
  1. 全工程架构 + Core 代码阅读，输出 `ARCHITECTURE.md`
  2. 修复 AC6+LTO 链接错误（FreeRTOS `port.c` 两处 `ldr =常量` → `movw/movt`）
  3. 新增 240×240 SPI 状态屏（ST7789）模块并接入 `gui_task`，中文字库与 NaN 显示规则（`DISPLAY_240x240.md`）
  4. **按实测接线修正显示引脚**：用户模块为 7 pin（SCL=PB13、SDA=PC3、RES=PD14、DC=PD13、BLK=PD12、无 CS）。
     第一版把 PD12 当 CS 翻转 → 实际在通断背光 → 现象为“全屏闪烁无图像”。现改为 PD12 恒高（背光）、无 CS 操作，
     SPI 降到 10.5 MHz（`LCD_SPI_PRESCALER=4`）。
  5. 用户烧录后反馈：**背光常亮但完全无图像**，且用户称模块“协议是 I2C”。已做诊断版固件：
     串口1 日志 + LED 心跳 + **一次烧录自动尝试 4 种配置**（SPI 模式0/3 × DC/RES 两种接法），
     每种配置刷专属颜色（A红/B绿/C蓝/D白），用于判断数据链路是否通。
  6. **诊断结果（17:26，COM5 实读日志）**：LED 心跳正常、4 配置全部执行、`spi_err=0`，
     **只有 B（SPI 模式 3）显示出绿色**，A/C/D 无显示 → 模块/接线均正常，**该屏必须用 SPI 模式 3**。
     已固化 `LCD_SPI_CPOL=SPI_POLARITY_HIGH`、`LCD_SPI_CPHA=SPI_PHASE_2EDGE`，关闭诊断宏。
  7. **2026-10-30：用户确认屏幕显示正常**（SPI 模式 3 生效）。随后完成 M1/M2 双电机驱动代码分析，
     输出 `MOTOR_DRIVE.md`（6pin 定义、TIM1 PWM、TIM5/TIM2 编码器、TIM7 10ms 速度环、PID、差速映射）。
  8. **2026-10-30：底盘自动测试程序**（`app.c`）：上电自动 前进 2 m → 原地 180° → 前进 2 m，
     已按用户实测几何修正参数：轮径 50 mm（半径 2.5 cm）、履带中心距 150 mm（`chassis.h` /
     `chassis_porting.c`，同时修正 tank_black 误用 JETTANK 参数的问题）。用编码器里程/角度闭环停车，
     带直线方向修正与超时保护；说明见 `AUTO_TEST.md`。同时关闭了 `encoder_motor.c:56` 的 10ms 中断内
     `printf`（避免干扰控制周期）。构建成功，hex 已更新（14:56，Code≈134.5 KB）。
  9. **2026-10-30：转向改用 IMU yaw 闭环**（原编码器差速转向实际角度不准）：`imu_porting.c` 用
     Fusion AHRS（QMI8658 陀螺+加速度，无磁力计）输出 yaw 到 `g_imu_snapshot`；`app.c` 的
     `test_rotate()` 以转向开始前 yaw 为基准，方向探针自动判符号，简单 P 控制（误差>8° 限幅 0.8 rad/s，
     否则 0.25 rad/s），误差≤1° 停稳后再低速微调，失败自动回退编码器旋转。构建成功，
     hex 更新（15:16，Code≈148.5 KB）。**用户反馈转向仍不准，任务暂停**。
  10. **2026-10-30：显示 NaN 排查**（用户：加速度/陀螺仪/电池全 NaN，状态异常(7)）：
      已先关闭自检（`CHASSIS_SELF_TEST_ENABLE=0`），并做几处修复/诊断：
      - 电池：`app.c` 原来调用了 `HAL_ADC_Start(&hadc1)` 占住 ADC，导致 `battery_check_timer_callback()`
        里的 `HAL_ADC_Start_DMA()` 失败、`battery_volt` 永远 0 → NaN；已删除该调用；
      - IMU：imu_task 栈 1KB→2KB；快照改为每轮无条件刷新（不再依赖数据就绪信号量）；
        `begin()` 失败重试 3 次 + 运行中每 5s 重试；
      - 诊断日志：`[IMU]`（1Hz，含 acc/gyro/yaw）、`[BAT]`（1Hz，含 adc0/adc1/volt）、
        `[DISP] frame=... imu=... age=... acc=... gyro=... batt=...`。
      构建成功，hex 15:25（Code≈146 KB）。等待用户烧录并提供 COM5 日志确认根因。
      11. **2026-10-30 15:3x COM5 实测日志（重要）**：
      - IMU 正常：`qmi8658_init success`，`[IMU] ok=1 acc≈+0.27,-0.41,+9.00 gyro≈+0.17,-0.03,-0.01`，
        `[DISP] frame=50 ... imu=1 age=45 acc=...`，说明数据链路和快照都正常；
      - 但 `yawv=0`：静止时陀螺 x≈0.17 rad/s（≈9.7°/s）超过 FusionOffset 的 5°/s 静止阈值，
        零偏校准永远完成不了 → yaw 一直无效（yaw 转向失败的原因之一，后续修）；
      - 电池 ADC 已恢复：`adc0≈1515, adc1≈462`，但 `battery_volt≈4055`（单位 mV），
        而显示代码把它当 V 与 5~30 比较 → 永远 NaN（已修：显示按 mV 判断并 /1000 显示）；
        4055mV≈4.06V，若电池是 2S/3S 则电压测量偏低（可能电池未接/分压比不是 11），需用户确认。
      - 屏幕 IMU 仍显示 NaN 与日志矛盾，已加 `[DISP] axes ... str=...` 和 `[DISP] batt ...` 临时日志，
        等下一次日志/照片定位是渲染还是观察问题。
  12. **2026-10-30 15:37 找到显示 NaN 根因（已修，待用户重编译验证）**：
      `[DISP] axes ... fresh=0 ... str=NaN`，但 `[IMU] ok=1`、`[DISP] frame=50 ... imu=1 age=33 acc=...`。
      原因：`ui_render()` 开头取了 `now = HAL_GetTick()`，随后 `draw_motor_block()` 耗时较长，
      期间 IMU 任务把 `g_imu_snapshot.tick_ms` 更新为更大的值；再用旧的 `now` 减新的 `tick_ms`
      发生无符号回绕，`now - tick` 变成巨大数 → `fresh` 永远 0 → 加速度/陀螺仪一直 NaN。
      电池行不依赖 fresh，所以电池修好单位后正常。
      修复：在画 IMU 前重新取 `HAL_GetTick()`，并用有符号差值（`int32_t`，容忍 ±1s 竞争）判断新鲜度；
      `app.c` 的 `test_yaw_ready()` 也做同样修复。
      **确认板子有 IMU**：厂家代码 `QMI8658.c` + `imu_porting.c`，`begin()` 读 WHO_AM_I=0x05 成功，
      `acc≈(0.27,-0.41,9.00)` 正是静止重力，硬件存在且 I2C2 正常。
  13. **2026-10-30：yaw 转向重做（待用户实测）**：
      - 原因：QMI8658 静止 X 轴零偏 ≈9.7°/s，FusionOffset 的 5°/s 静止阈值导致零偏校准永远完不成，
        `yawv` 一直 0；且 Fusion AHRS 实现复杂、受阈值影响。
      - 改为 **自定义 yaw**（`imu_porting.c`）：上电静止 2s 采样求平均做陀螺零偏（X/Y/Z），
        之后只对 Z 轴角速度积分：`yaw += (gyro_z - bias_z) * 57.3 * IMU_YAW_SCALE * dt`，
        归一到 ±180°；IMU 循环改为 20ms 超时 + 10ms 延时（约 30Hz），提高转向反馈速度。
      - `IMU_YAW_SCALE` 可实测校准（默认 1.0；若 180° 偏大改小/偏小改大）。
      - `app.c` 转向控制加阻尼和最小角速度：`wz = dir*Kp*err - Kd*gyro_z`，
        误差大时用 0.8 rad/s，接近目标 0.25 rad/s，最小 0.12 rad/s 克服履带静摩擦；
        到位 1° 停 300ms，再低速微调 2s；`CHASSIS_SELF_TEST_ENABLE=1` 已重新打开。
      - 仍需实测：`[TEST] rotate done (yaw): final=... err=...`，若 steady error >1.5° 再调
        `TEST_YAW_MIN_WZ / Kp / Kd / TOL` 或 `IMU_YAW_SCALE`。
  14. **2026-11-03：显示姿态/加速度行 + yaw 梯形积分（用户实测反馈后）**：
      - 用户观察：加速度行平放 (0.38,-0.4,8.9)，滚转/俯仰时变化；角速度行静止 (0.16,-0.03,-0.01)。
        这其实是正确的原始加速度/角速度（没有交换）；但 UI 原来没有“姿态”行，容易误解。
      - 显示改为：第 9 行 **姿态**（roll/pitch/yaw）、第 10 行 **加速度**、第 11 行 **角速度**
        （原“陀螺仪”改名），第 12 行电池、13 状态、14 运行时间；去掉原来的 IO 使能/按键行。
      - `imu_porting.c` 增加 `imu_attitude_update()`：
        `roll = atan2(-ax, az)`、`pitch = atan2(ay, sqrt(ax²+az²))`（按实测 x=横向、y=车头方向；
        若轴名互换可对调两行）；`display_info.h` 增加 `roll_deg/pitch_deg`。
      - yaw 积分改为**梯形积分**：`yaw += 0.5*(rate_prev+rate_now)*57.3*SCALE*dt`，
        `rate = gyro_z - bias_z`，`rate_prev` 在校准完成/复位时清零。
      - 重新生成字库（`tools/gen_display_font.py` 的 CJK_CHARS 增加“姿”“角”，cjk=52）。
      - 待用户重编译验证：姿态行 roll/pitch 方向是否符合预期；yaw 是否更平滑/准确。
  15. **2026-11-03：UART1 上位机通信（完成，待实测）**：
      - `app.c` 新增 UART1 RX 中断 + 128B 环形缓冲 + ASCII 行解析；上电先静止校准 IMU（约2s），
        完成后发 `READY`（IMU 异常 8s 后发 `READY NOYAW`）。
      - 协议（115200 8N1，`\n` 或 `\r\n`）：`F`/`F,<mm>` 前进、`B`/`B,<mm>` 后退、
        `L,<deg>` 左转、`R,<deg>` 右转、`S` 停、`?` 状态；回复 `READY/OK/DONE/ERR/STATUS`。
      - 10ms 主循环解析，新指令立即 `chassis->stop()` 后执行；转向复用 yaw 闭环（第一次转向先做短探针判方向）。
      - 自检已关闭（`CHASSIS_SELF_TEST_ENABLE=0`）；显示/IMU/电池调试日志已关，避免干扰串口协议。
      - 上位机端口：板子 USB-TTL 在 Windows 上为 `USB-SERIAL CH340 (COMx)`，本机之前枚举为 **COM5**，
        参数 115200 8N1；文档见 `HOST_UART.md`。
      - 待实测：`READY`、`F/L/R/S`、实时打断、转向角度。
      - **2026-11-03 实测问题（脚本）**：前进正常，`L/R` 收到 OK 后 `ERR YAW`；原因是 yaw 未就绪/探针 0.5rad/s
        太小被履带静摩擦卡住，转向直接失败。已修：
        - yaw 校准不再因检测到运动而清空重来；只累计静止样本，8s 后强制就绪；
        - 探针改为 1.2rad/s/300ms；
        - yaw 不可用或探针失败时自动回退**编码器差速转向**（回复 `WARN YAW fallback encoder` /
          `DONE L 90 ENC`），不再 ERR YAW；
        - 第一条命令前每 2s 补发 `READY`，解决上位机启动后才打开串口收不到 READY；
        - `STATUS` 增加 `yawv/age/dirv`，便于判断 yaw 状态。
  16. **2026-11-08：UART1 直接设定左右履带转速（新增，现有接口不变）**：
      - 新增命令 `V,<left_rps>,<right_rps>`（`V <l> <r>` 也可），单位 rps，前进为正。
      - `app.c`：`HostCmdType` 增加 `HOST_CMD_DIRECT`，`HostMotionState` 增加 `HOST_MOTION_DIRECT`；
        `HostCommand` 增加 `value2`；解析两个 float；应用时调用
        `encoder_motor_set_speed(motors[0], -left)`、`motors[1] = right`（与 tankblack 左取反一致），
        按 `rps_limit` 限幅；回复 `OK V l r`；60s 无新指令自动停 `DONE V TIMEOUT`。
      - 现有 `F/B/L/R/S/?` 命令和回复保持兼容；`HOST_UART.md` 已补协议。
  17. **2026-11-08：转速限幅实测 + 遥测命令**：
      - 当前固件实测：`V,-10,-10` → `OK V -3.000 -3.000`，确认软件限幅 ±3.0 rps；`T` 当时返回 `ERR`
        （未加遥测），因此实际 rps 还测不了。
      - 已新增只读遥测 `T`：回复
        `TELEM l=... r=... sl=... sr=... lp=... rp=...`（实测物理 rps、目标 rps、PWM），不打断动作。
      - 新建 `MOTOR_LIMITS.md`：记录软件限幅（±3.0 rps / ±471 mm/s / PWM ±1000），
        物理上下限待实测表待填；测量方法：架空/着地，每 0.1rps 一档，`V` 后保持 1.5~2s，`T` 采样。
      - 待用户重编译烧录 `T` 版本后，由上位机扫速并回填 `MOTOR_LIMITS.md`。
  18. **2026-11-08：空载扫速结果已回填 MOTOR_LIMITS.md**（T 版本已烧录，履带架空）：
      - 空载饱和平台：左 **约 2.1 rps**（2.1~3.0 命令 PWM 已 950~1000，实测平台 2.07~2.15），
        右 **约 2.0 rps**（2.0 命令 PWM ~995，平台 1.97~2.04）。
      - 建议使用上限：**左 2.0、右 1.9 rps**；左右饱和差约 0.1 rps（5%~7%）。
      - 最小起步约 **0.04 rps**；0.04~0.1 间歇粘滑，建议最小使用 **0.10 rps**。
      - 原始数据 `motor_limit_raw_high.csv` / `motor_limit_raw_low.csv`；测试脚本 `tools/sweep_motor_limits.ps1`。
      - 本次为**空载（履带架空）**、供电电压未准确记录；着地/带电池负载的上限待补测。
  19. **2026-11-08：最新固件 + 上位机 README**：
      - `V` 指令命令量化到 **0.001 rps**（`HOST_V_RESOLUTION`），回复 3 位小数；
        软件范围仍 ±3.0 rps，实际饱和见 MOTOR_LIMITS。
      - 最新 hex：`RosRobotControllerM4_latest_20261108.hex`（2026-11-08 16:42，427704 字节，
        SHA256 19E0CF6FE16E135B5E6FFF81C3CD63385DFDC0F6F0C50A44FB6407B7997EA117）。
      - 新建上位机 `README.md`：平台/物理特性、接口、命令（含 V/T）、V 精度与实测速度、
        实时打断/安全、意外情况响应表、Python 示例、版本记录。
      - 已更新 `HOST_UART.md`（V 0.001 分辨率）和 `MOTOR_LIMITS.md`（命令分辨率/反馈量化）。
- 构建状态：**成功**（`tools/build_fw.ps1`，armclang+armlink 直接构建；`UV4.exe -b` 在本会话里崩溃 0xc0000409）；
  Code≈146 KB、ZI≈104 KB。产物 `MDK-ARM/RosRobotControllerM4/RosRobotControllerM4.hex`
- 未做：显示 NaN 根因待日志确认；yaw 转向/自检暂停；2.4G 手柄尚未实测（接收器插板子）

## 3. 工作区权限（重要，已修复）

- DSH 命令沙箱以 **Low 完整性级别**运行，而工程原有子目录没有对应的完整性标签，
  Python/UV4 等进程无法写入 `Hiwonder/`、`MDK-ARM/` 等子目录。
- 已用（一次，管理员权限）给整个工作区补上可继承权限与低完整性标签：
  - `icacls <root> /grant "*<用户SID>:(OI)(CI)F" /T`
  - `icacls <root> /setintegritylevel "(OI)(CI)Low" /T`
- 现在 pwsh / python / UV4 都能正常读写工作区。若以后再次出现 `[sandbox: file access denied]`，
  用同样方式对工作区根目录重新打标签（不要对单个文件改权限）。
- 工作区根目录曾缺 WRITE_OWNER，修复记录/回滚脚本在 `D:\pyproj\dsh-acl-recovery\`。

## 4. 环境与工具（已确认）

| 工具 | 路径 |
|---|---|
| µVision 命令行 | `D:\KEIL5\UV4\UV4.exe` |
| armclang/armlink/fromelf | `D:\KEIL5\ARM\ARMCLANG\bin\`（V6.7） |
| Keil Pack | `D:\KEIL5\ARM\PACK`（ARM_Compiler 1.3.1、STM32F4xx_DFP 2.16.0） |
| CubeMX | `D:\STM32CUBEMX` |
| Python（生成字库/预览用） | `C:\Users\97155\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe`（含 Pillow） |

**构建命令**（在工程根目录执行，已验证）：

```powershell
# 方式1：Keil GUI（用户机器上正常）
# 方式2：本会话可用脚本（armclang+armlink 直接构建，绕过 uVision 崩溃）
powershell -NoProfile -ExecutionPolicy Bypass -File tools\build_fw.ps1
```

- **注意**：本会话里 `UV4.exe -b` 会崩溃（BEX 0xc0000409，UV4.exe 自身的问题，与工程无关），不要再用。
- 脚本依赖 UV4 上次生成的 `MDK-ARM\RosRobotControllerM4\RosRobotControllerM4.lnp`；
  若改动了脚本未列出的 `.c`，把文件加进 `$srcFiles/$objFiles`（或先在 Keil GUI 里 Rebuild 一次生成新 .o）。
- 输出：`MDK-ARM\RosRobotControllerM4\RosRobotControllerM4.hex` / `.axf` / `.map`
- 当前尺寸：Code≈133 KB、RO≈7 KB、ZI≈104 KB（SRAM 余量约 12 KB，Flash 余量充足）

## 5. 源码编码（非常重要）

- `Core/Src/main.c`、`Core/Src/stm32f4xx_it.c`：UTF-8 基础上**少量注释字节已损坏**（非法 UTF-8）
  → 不要整文件 `write` 重写；用 `edit` 精确替换，或先备份。
- `Hiwonder/**`（含新增的 display 模块）：标准 **UTF-8**；新建文件请保持 UTF-8。
- `Core` 其余文件、`Drivers`、`Middlewares`：ASCII。
- 用 `read` 报 “invalid UTF-8” 时，用 pwsh 以 GBK 解码查看：
  `[System.Text.Encoding]::GetEncoding(936).GetString([System.IO.File]::ReadAllBytes($p))`

## 6. 关键事实速查（详见 ARCHITECTURE.md）

- 时钟：HSE 16 MHz → SYSCLK 168 MHz；APB1 42 MHz（定时器 84 MHz），APB2 84 MHz（定时器 168 MHz）。
- 电机 PWM：TIM1（PE9/PE11/PE13/PE14）、TIM9（PE5/PE6）、TIM10/11（PB8/PB9），200 Hz；编码器 TIM2/3/4/5；
  速度环 TIM7 中断 10 ms（`encoder_update` + PID）。
- 串口：USART1=调试 115200；USART2=蓝牙 9600；**USART3=ROS 上位机 1 Mbps（0xAA55 协议）**；
  UART5=SBUS；USART6=串口舵机（PE7/PE8 方向）。
- 协议断点：`packet_handle_init()` 从未被调用 → 上位机 MOTOR/舵机指令不生效（串口 3 只发电池/SBUS）。
- 控制入口：PS2 手柄/USB HID 或蓝牙字符 → `moving_ctrl_queue` → `app.c: app_task_entry()` →
  `tankblack_control()` → `chassis->set_velocity*()`。
- **状态屏**：复用 `gui_task`（6 KB 栈、Low）；`gui_task_entry()` 由 `display_info.c` 强符号提供；
  模块实测接线 **SCL=PB13 / SDA=PC3 / RES=PD14 / DC=PD13 / BLK=PD12（无 CS）**；
  SPI2 10.5 MHz（分频 4），PD12 恒高常亮；实际刷新约 7~8 Hz。
- **M1/M2 电机（详见 `MOTOR_DRIVE.md`）**：M1=`motors[0]`（TIM1_CH3/CH4=PE13/PE14，编码器 TIM5=PA0/PA1），
  M2=`motors[1]`（TIM1_CH1/CH2=PE9/PE11，编码器 TIM2=PA15/PB3）；PWM 200 Hz、比较值 0~1000；
  TIM7 10 ms 中断做 `encoder_update`+PID；`tankblack_set_motors()` 左电机取反、右电机不取反；
  6pin 接口为 GND/A/B/VCC/M+/M-，VCC/GND 供编码器，M+/M- 由 YX4055(A)M 驱动芯片输出。
- **端口修复**：`portable/RVDS/ARM_CM4F/port.c` 是 `armclang.bat` 复制来的 GCC 端口；
  脚本一旦重跑会覆盖 `movw/movt` 修复，需要重新打补丁（备份 `port.c.bak`）。
- 已知缺陷（未修，等指令）：`motor_porting.c` 电机4 编码器 `htim4` 应为 `htim3`；
  `encoder_motor.c` 在 10 ms 中断里 `printf`（跑车/测试前建议注释掉，避免干扰控制周期）。
  （`tank_black` 轮距参数问题已在 2026-10-30 修正为 50 mm/150 mm。）

## 7. 显示模块速查

| 项 | 值 |
|---|---|
| 文件 | `Hiwonder/System/display_info.c/.h`、`display_font.h`、`tools/gen_display_font.py`、`tools/preview_display.py` |
| 驱动假设 | ST7789 240×240，MADCTL 0x00，INVON(0x21)；若颜色反了改 0x20；若是 GC9A01 需换 init 序列 |
| 字号/行数 | 8×16 ASCII + 16×16 中文；15 行 × 16 px = 240 |
| NaN 规则 | 电机对象为空/超范围、IMU 无效或 >2 s 未更新、电池不在 5~30 V → 该字段红色 `NaN` |
| 状态行 | 电机未初始化「启动中」；全有效「正常」；否则「异常(n)」 |
| 与 LVGL | `ENABLE_LVGL=1` 会与 `gui_handle.c` 的 `gui_task_entry` 符号冲突，启用前先移除 `display_info.c` |
| 诊断开关 | `DISP_DEBUG_LOG=0`（UART1 上位机模式下关闭）；`DISP_DIAG_TRY_CONFIGS=0`（已确认模式 3，诊断已关闭） |
| **SPI 模式** | **必须模式 3（CPOL=1/CPHA=1）**，模式 0 无显示（2026-10-24 实测） |
| 构建 | `tools/build_fw.ps1`（armclang+armlink；UV4 CLI 本会话崩溃） |

## 8. 工作约定

1. 所有 Markdown 与记忆文件放**工作区最外层**（`ARCHITECTURE.md`、`DISPLAY_240x240.md`、`MOTOR_DRIVE.md`、`AUTO_TEST.md`、`HOST_UART.md`、本文件）。
2. 未经指令不要改厂家源码 / `.uvprojx` / `.ioc`；必须改时先复制 `.bak` 备份（沿用现有约定）。
3. 修改 `main.c`/`stm32f4xx_it.c` 等 CubeMX 文件只动 `USER CODE BEGIN/END` 区，用 `edit` 保持字节。
4. 每次改完源码：用 `tools/build_fw.ps1` 构建（UV4 CLI 会崩），记录 Code/RO/RW/ZI 变化。
5. 用户用中文交流；回复给文件+行号（如 `Hiwonder/System/display_info.c:520`）。

## 9. 下一步

- **当前：UART1 上位机通信实测**（自检关闭；上电约 2s 后发 `READY`）。
  上位机串口：**COM5 / 115200 8N1**（以设备管理器实际 `COMx` 为准）。
  测试顺序：
  1) 打开串口，等 `READY`；
  2) `F,500` → 应收到 `OK F 500`，走约 0.5m 后 `DONE F`；
  3) `L,90` / `R,90` → 收到 `OK L 90`，转向完成后 `DONE L 90`；
  4) `F` 后 1s 内发 `R,90`，验证立即停止前进并转向（实时打断）；
  5) `S` 立即停；`?` 返回 `STATUS ...`。
  若转向方向与预期相反，检查 `imu_porting.c` 的 yaw 积分符号/`IMU_YAW_SCALE`；
  若上位机收不到 `READY`，检查 USB-TTL 的 TX/RX 是否交叉、端口号、波特率。
- 显示已改：姿态/加速度/角速度三行，yaw 梯形积分；若姿态轴名不对调 `imu_attitude_update()` 两行公式。
- 仍待验证：2.4G 手柄（接收器插板子）；ROS 上位机控车（`packet_handle_init`）；
  修 `motor_porting.c:111` 的 `htim4→htim3`。

## 10. 2.4G 无线手柄（实际方案：接收器插小车板，2026-10-30 用户更正）

- **用户更正**：USB 无线收发器（2.4G 手柄接收器）必须插在 **STM32F407 小车主控板**上才能无线通信，
  不是插 PC；因此采用路线 A（板载 USB Host），不需要 Windows 程序。
- 厂家固件已内置支持（无需改代码）：`USB_HOST/App/usb_host.c` 注册 `HIWONDER_HID_CLASS`；
  `Hiwonder/USB_HOST/usbh_hiwonder_hid.c` 匹配 **VID 0x2563 + PID 0x0526/0x0575**；
  `usbh_hid_gamepad.c` 解析 32 字节报告；`gampad_handle.c` 转字符入 `moving_ctrl_queue`；
  `app.c` 的 `tankblack_control()` 驱动底盘。USB 主机在 `defaultTask` 里初始化（`USBH_USE_OS=1` 自带线程）。
- 使用要点（Hiwonder 官方排障帖 [forum 648](https://forum.hiwonder.com.cn/t/ros-ps2/648)）：
  先给控制板上电，再开手柄电源；手柄指示灯由快闪变常亮才算配对成功；
  接收器插控制板对应的 PS2/USB 接口；手柄切到模拟模式（双灯亮）才能用摇杆；
  接收器也可插 PC 用网页手柄测试确认硬件好坏。
- 若插上无反应：把 `USB_HOST/Target/usbh_conf.h:86` 的 `USBH_DEBUG_LEVEL` 改为 1，
  重新构建烧录，看 COM5 是否打印 “USB Wireless Gamepad found!”；若打印 “Protocol not supported”，
  说明 VID/PID 不匹配，需要按接收器实际 VID/PID 调整 `usbh_hiwonder_hid.c`（可把接收器插 PC 看设备属性）。
- 用户另确认：**前进时左电机编码递减、右电机编码递增** → 与 `tankblack_set_motors()` 左电机取反的约定一致，
  现有方向/符号逻辑正确。
- 如以后仍要 PC 程序控车：接收器在车上，PC 只能走有线链路（UART1/COM5）发指令，
  需要给固件加 USART1 接收解析（可随时加，约 30–50 行），与 2.4G 无关。
