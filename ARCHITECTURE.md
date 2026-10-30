# RosRobotControllerM4 工程架构与 Core 代码导读

> 本文档基于对厂家原始工程（未修改）的静态阅读整理：目录结构、构建配置、Core 代码逐文件说明、
> 时钟/外设/中断/RTOS 资源映射、应用层数据流，以及当前工程状态与风险点。
> 阅读时无需编译，所有结论均来自源码与 `.uvprojx`/`.sct`/`.map`/构建日志。

- 芯片：**STM32F407VET6**（Cortex-M4F，512 KB Flash / 128 KB SRAM + 64 KB CCM）
- 板卡/产品：**Hiwonder RosRobotController M4**（RRC 主控板）
- 上层设备：树莓派/Jetson 等 ROS 主机（USART3），PS2 手柄（USB HID），SBUS 遥控器，蓝牙串口
- 应用对象：**双电机履带底盘（TANKBLACK）**
- 工程文件：`MDK-ARM/RosRobotControllerM4.uvprojx`（Keil MDK，ArmClang V6.7）

---

## 1. 顶层目录与分层

| 目录/文件 | 作用 |
|---|---|
| `Core/` | CubeMX 生成的 MCU 初始化层（`Src/` 外设初始化 + `Inc/` 配置头文件）。**本次重点阅读对象** |
| `Drivers/` | ST HAL 驱动 + CMSIS（只读第三方，不修改） |
| `Middlewares/` | FreeRTOS V10.2.1（含 CMSIS-RTOS V2 包装）、STM32 USB Host Library |
| `Third_Party/` | LVGL 8.x、U8g2、Lw（lwmem/lwrb/lwpkt/lwshell）、SEGGER RTT、Fusion（AHRS） |
| `Hiwonder/` | **厂家应用层**：Peripherals（硬件无关外设对象）、Portings（硬件适配/任务入口）、Chassis（底盘运动学）、Misc（协议/CRC/PID/日志）、System（业务逻辑）、LVGL_UI、USB_HOST |
| `USB_HOST/` | CubeMX 生成的 USB Host 应用与配置（`usb_host.c`、`usbh_conf.c`） |
| `MDK-ARM/` | Keil 工程、启动文件（`startup_stm32f407xx.s`）、scatter 文件、编译产物 |
| `RRC升级脚本_通用例程/` | 厂家 RRC v1.2 升级脚本：用新文件覆盖工程文件，并调用 `armclang.bat`（当前工程已升级过，QMI8658 等新文件已就位） |
| `RosRobotControllerM4.ioc` | CubeMX 工程配置（27 个外设 IP） |
| `armclang.bat` | 把 `FreeRTOS/Source/portable/GCC` 整体复制到 `.../portable/RVDS`，用于修复 CubeMX 重新生成后 FreeRTOS 源文件缺失/路径引用问题 |
| `定时器框图.png` | 厂家提供的定时器资源框图 | 
| `Core/Inc/Backup/`、`Core/Src/Backup/` | (.bak) 早期快照，不参与编译 |

分层关系（自下而上）：

```
硬件
 └─ Drivers (HAL/CMSIS) + MDK-ARM 启动/散列
     └─ Core：时钟、GPIO、TIM、USART、SPI、I2C、ADC、DMA、CRC、NVIC、FreeRTOS 对象
         └─ Middlewares：FreeRTOS 内核 + USB Host
             └─ Hiwonder/Peripherals：与硬件无关的设备对象（button/led/buzzer/imu/pwm_servo/serial_servo/encoder_motor/display）
                 └─ Hiwonder/Portings：把对象绑定到具体引脚/外设，并提供 RTOS 任务入口（*_porting.c）
                     └─ Hiwonder/Chassis：差速/麦轮/阿克曼运动学（对象 + 函数指针）
                         └─ Hiwonder/Misc：串口协议 packet、CRC、PID、SBUS、日志、newlib 重定向
                             └─ Hiwonder/System：业务逻辑（app/packet_handle/gampad_handle/gui_handle/battery_handle）
                                 └─ Hiwonder/LVGL_UI：GUI Guider 生成的界面（当前 `ENABLE_LVGL=0` 未启用）
```

---

## 2. 构建系统（Keil MDK / ArmClang）

来自 `MDK-ARM/RosRobotControllerM4.uvprojx`、`*.sct`、`*.map`、`*.build_log.htm`：

| 项目 | 值 |
|---|---|
| IDE / 工具链 | µVision V5.24.2，**ArmClang V6.7**（AC6）；`Toolchain Path: D:\KEIL5\ARM\ARMCLANG\Bin` |
| Device | STM32F407VETx |
| C 预处理宏 | `USE_HAL_DRIVER, STM32F407xx, LV_CONF_INCLUDE_SIMPLE, LV_LVGL_H_INCLUDE_SIMPLE` |
| C 标准 | C99 选项开启，`v6Lang=6`（GNU 方言）；优化 `-O0`（Optim=0） |
| LTO | **开启**（`v6Lto=1`，映射表中出现 `lto-llvm-*.o`） |
| 其它编译选项（取自 .dep） | `-ffunction-sections`、`-gdwarf-3`、关闭 packed 等告警（`-Wno-packed -Wno-missing-prototypes ...`） |
| 链接 | 默认 scatter；输出名 `RosRobotControllerM4` |
| 启动文件 | `MDK-ARM/startup_stm32f407xx.s`（`Core/Startup/startup_stm32f407vetx.s` **未参与编译**） |
| RTE 组件 | Keil.ARM Compiler I/O：STDOUT/STDIN/STDERR/TTY（User 变体，自动加入 `retarget_io.c`） |
| 文件组 | 22 组：Application/User/Core(13)、Drivers/CMSIS(1)、HAL Driver(25)、FreeRTOS(10)、USB Host(8+2)、RTT(2)、Fusion(3)、LW(5)、U8g2(43)、LVGL src(107)+porting(4)、Hiwonder（USB_HOST 3 / LVGL_UI 15 / Peripherals 11 / Misc 8 / Chassis 7 / Porting 15 / System 11，含新增的 `display_info.c/h` 与 `display_font.h`） |

散列文件 `MDK-ARM/RosRobotControllerM4/RosRobotControllerM4.sct`：

```
LR_IROM1 0x08000000 0x00080000   ; 512KB Flash
  ER_IROM1 0x08000000 0x00080000 ; 代码/常量
  RW_IRAM1 0x20000000 0x0001C000 ; 112KB SRAM1
  RW_IRAM2 0x2001C000 0x00004000 ; 16KB SRAM2
```

> CCM（0x10000000，64KB）**不在 scatter 中**，由 `Hiwonder/Portings/lwmem_porting.c` 手工交给 lwmem 管理。

**当前构建状态**：已修复（2026-10-24），命令行构建通过：

```
*** Using Compiler 'V6.7', folder: 'D:\KEIL5\ARM\ARMCLANG\Bin'
Build target 'RosRobotControllerM4'
compiling display_info.c...
linking...
Program Size: Code=132444 RO-data=6384 RW-data=104 ZI-data=106128
"RosRobotControllerM4\RosRobotControllerM4.axf" - 0 Error(s), 0 Warning(s).
```

产物：`MDK-ARM/RosRobotControllerM4/RosRobotControllerM4.hex`（约 381 KB）。

修复前的链接错误是：`RosRobotControllerM4.axf: error: out of range pc-relative fixup value`
（`ldr r0, =0xE000ED08`、`ldr.w r0, =0xE000ED88`）。原因：`Middlewares/.../portable/RVDS/ARM_CM4F/port.c`
实际与 `GCC/ARM_CM4F/port.c` 的 MD5 相同（`armclang.bat` 复制而来，是 GNU 语法端口），
naked 函数里的 `ldr =常量` 字面量池在 AC6 + LTO 下会超出 4 KB 范围。
处理：把这两条指令改成等价的 `movw + movt`（保留 LTO 与其它工程配置不变），
原文件已备份为 `port.c.bak`。详见 `DISPLAY_240x240.md` 与第 11 节。


---

## 3. 时钟树（`Core/Src/main.c: SystemClock_Config`）

`HSE_VALUE = 16 MHz`（见 `Core/Inc/stm32f4xx_hal_conf.h`）

| 时钟 | 值 | 说明 |
|---|---|---|
| PLL | M=8, N=168, P=2, Q=7 | 16MHz/8×168/2 = **168 MHz** |
| SYSCLK / HCLK | 168 MHz | AHB div1 |
| PCLK1 (APB1) | 42 MHz | div4；APB1 定时器时钟 = 84 MHz |
| PCLK2 (APB2) | 84 MHz | div2；APB2 定时器时钟 = 168 MHz |
| Flash 等待 | 5 WS | `FLASH_LATENCY_5` |
| HAL 时基 | TIM14，1 ms | `stm32f4xx_hal_timebase_tim.c`（SysTick 只给 FreeRTOS） |
| 看门狗/电源 | 开启 PWR、CSS | `HAL_RCC_EnableCSS()` |

---

## 4. Core 代码导读（`Core/Inc` + `Core/Src`）

### 4.1 `main.c`（355 行，启动与时钟）

- 进入 `main()` 后先于 `HAL_Init()`：
  - `LOG_INIT()`（`Hiwonder/Misc/log.h`，默认 DEBUG，`LOG_USE_RTT=1`）、`SEGGER_RTT_Init()`
  - `lwmem_assignmem(lwmem_regions)` 初始化动态内存（CCM 64KB + RAM 38KB 静态块）
- `HAL_Init()` → `SystemClock_Config()` → 手工 `__HAL_RCC_I2C1/UART5/DMA1_CLK_ENABLE()`
- 外设初始化顺序：GPIO→DMA→USART1→SPI2→TIM1→TIM2→TIM5→TIM9→TIM10→TIM11→I2C2→UART5→USART2→USART3→USART6→TIM7→TIM3→TIM4→TIM13→CRC→TIM12→ADC1
- `MX_NVIC_Init()`：除 HAL 时基(TIM14, 优先级 0) 外，**所有外设中断优先级统一 5**（子优先级 0）
  与 `FreeRTOSConfig.h` 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5` 对齐，可在 ISR 里调用 FromISR API
- `LOG_DEBUG("Start...\r\n")` → `packet_init()`（在 `Hiwonder/Portings/packet_porting.c` 中实现）
- `osKernelInitialize()` → `MX_FREERTOS_Init()` → `osKernelStart()`，之后不再返回
- 附：`i2c_scan()` 调试函数（默认被注释）、`Error_Handler()` 关中断死循环、HAL tick 回调用 TIM14 递增

### 4.2 `freertos.c`（581 行，RTOS 对象定义）

CubeMX 生成的“弱定义”容器：所有任务/定时器入口都是 `__weak`，由 `Hiwonder/**` 里的同名强符号覆盖。
详见第 6 节资源表。

### 4.3 外设初始化文件

| 文件 | 内容要点 |
|---|---|
| `gpio.c` | 所有引脚模式/初值：串口舵机方向 PE7/PE8、LCD 控制 PD11~PD14、PWM 舵机 PA11/PA12/PC8/PC9、蜂鸣器 PA8、IMU 中断 PB12（上拉+上升沿 EXTI）、按键 PE0/PE1、MOTOR_ENABLE PD3（输入，未使用）；未使用引脚统一配为 ANALOG |
| `tim.c` | 11 个定时器：TIM1/9/10/11 PWM（200Hz），TIM2/3/4/5 编码器接口，TIM7 10ms 控制节拍，TIM12 蜂鸣器定时，TIM13 舵机软 PWM，见第 5 节 |
| `usart.c` | 5 个串口 + 对应 DMA（UART5/USART2/USART3 有 DMA；USART1 调试；USART6 串口舵机、无 DMA、靠 TXE/TC/RXNE 中断 + PE7/PE8 收发使能） |
| `spi.c` | SPI2 主机（2 分频，模式 0，软件 NSS）+ DMA1_S4 发送，用于 ST7735 LCD |
| `i2c.c` | I2C2 400kHz + DMA1_S2/S7，用于 IMU（QMI8658/MPU6050） |
| `adc.c` | ADC1 扫描 2 通道：Rank1=VREFINT、Rank2=IN8(PB0 电池分压)；12bit；DMA2_S0 循环 |
| `crc.c` | 硬件 CRC 外设初始化 |
| `dma.c` | 仅使能 DMA1/DMA2 时钟 |
| `stm32f4xx_it.c` | 中断服务程序，**大量厂家自写逻辑**：编码器溢出计数、舵机软 PWM、蜂鸣器、串口舵机、IMU 信号量等（见 4.4） |
| `stm32f4xx_hal_msp.c` | 全局 MSP：SYSCFG/PWR 时钟、PendSV 优先级 15 |
| `stm32f4xx_hal_timebase_tim.c` | TIM14 作为 HAL 1ms 时基（HAL_InitTick/Suspend/Resume） |
| `syscalls.c` / `sysmem.c` | CubeIDE 生成的 newlib 桩，**未加入 Keil 工程**（真正的重定向是 `Hiwonder/Misc/syscall.c` + Keil RTE `retarget_io.c`） |
| `system_stm32f4xx.c` | CMSIS 系统初始化（SystemInit/SystemCoreClockUpdate） |

### 4.4 `stm32f4xx_it.c` 中的厂家中断逻辑

| ISR | 逻辑 |
|---|---|
| `TIM5_IRQHandler` | motor0 编码器溢出：按计数方向 `--/++ motors[0]->overflow_num` |
| `TIM2_IRQHandler` | motor1 编码器溢出 |
| `TIM4_IRQHandler` | motor2 编码器溢出 |
| `TIM3_IRQHandler` | motor3 编码器溢出 |
| `TIM7_IRQHandler` | **10ms 速度环**：`encoder_update(motors[i], 0.01, CNT)` ×4 → `encoder_motor_control(motors[i], 0.01)` ×4（PID → PWM） |
| `TIM8_BRK_TIM12_IRQHandler` | 蜂鸣器：UPDATE 拉高 PA8，CC1 拉低 PA8（软件 PWM，频率由 TIM12 ARR 决定） |
| `TIM8_UP_TIM13_IRQHandler` | 4 路 PWM 舵机分时软 PWM：UPDATE → 当前舵机引脚拉高并装载脉宽；CC1 → 拉低并切换到下一个舵机（5ms/路 → 50Hz 刷新） |
| `EXTI15_10_IRQHandler` | IMU 中断 PB12 → 释放 `IMU_data_readyHandle` 信号量 |
| `USART6_IRQHandler` | 串口总线舵机（LX 系列）：TXE/TC/RXNE 手工收发 + RS485 方向脚切换 + 完成信号量 |
| `USART2/3/5_IRQHandler` | 交给 HAL（HAL_UART_IRQHandler），DMA 空闲回调在 Portings 中注册 |
| `OTG_HS_IRQHandler` | USB Host HAL_HCD_IRQHandler（PS2 手柄） |
| `DMA1_Stream0~7_IRQHandler` | 分别对应 UART5_RX、USART3_RX、I2C2_RX、USART3_TX、SPI2_TX、USART2_RX、USART2_TX、I2C2_TX |
| `TIM8_TRG_COM_TIM14_IRQHandler` | HAL 时基 `HAL_TIM_IRQHandler(&htim14)` |

> 编码说明：`main.c`、`stm32f4xx_it.c` 中存在少量**损坏的非 ASCII 注释字节**（非法 UTF-8，按 GBK 解也是乱码，
> 疑似 GBK→UTF-8 转换时丢字节），编辑这两个文件时不要整文件重写，避免注释进一步损坏；
> `Hiwonder/**` 下源文件基本都是标准 UTF-8；其余 CubeMX 文件为 ASCII。

---

## 5. 外设与引脚映射

### 5.1 串口

| 外设 | 引脚 | 参数 | 用途 |
|---|---|---|---|
| USART1 | PA9 TX / PA10 RX | 115200-8N1 | 调试串口（`printf` 重定向到这里） |
| USART2 | PD5 TX / PD6 RX | 9600-8N1，DMA1_S5/S6 | 蓝牙模块（单字符遥控协议） |
| USART3 | PD8 TX / PD9 RX | **1 Mbps**-8N1，DMA1_S1(RX, 循环)/S3(TX) | **与 ROS 上位机的主通信**（`packet` 0xAA55 协议） |
| UART5 | PC12 TX / PD2 RX | **100 kbps，9 数据位，偶校验，2 停止位**，DMA1_S0 | SBUS 遥控接收机 |
| USART6 | PC6 TX / PC7 RX | 115200-8N1，PE7=TX_EN / PE8=RX_EN | 串口总线舵机（半双工 RS485） |

### 5.2 定时器

| 定时器 | 时钟 | 配置 | 频率/周期 | 用途 |
|---|---|---|---|---|
| TIM1 | 168 MHz | PSC 839 / ARR 999 | 200 kHz 计数 → **200 Hz PWM** | CH1 PE9、CH2 PE11 = 电机2；CH3 PE13、CH4 PE14 = 电机1（正/反两路） |
| TIM9 | 168 MHz | PSC 839 / ARR 999 | 200 Hz PWM | CH1 PE5、CH2 PE6 = 电机3 |
| TIM10 | 168 MHz | PSC 839 / ARR 999 | 200 Hz PWM | CH1 PB8 = 电机4（反向） |
| TIM11 | 168 MHz | PSC 839 / ARR 999 | 200 Hz PWM | CH1 PB9 = 电机4（正向） |
| TIM2 | 84 MHz | 编码器 TI12，ARR 60000 | — | 电机1 编码器：PA15 CH1、PB3 CH2 |
| TIM3 | 84 MHz | 编码器 TI12，ARR 60000 | — | 电机3 编码器：PB4 CH1、PB5 CH2 |
| TIM4 | 84 MHz | 编码器 TI12，ARR 60000 | — | 电机2 编码器：PB6 CH1、PB7 CH2 |
| TIM5 | 84 MHz | 编码器 TI12，ARR 60000 | — | 电机0 编码器：PA0 CH1、PA1 CH2 |
| TIM7 | 84 MHz | PSC 83 / ARR 9999 | **100 Hz（10 ms）** | 速度环/PID 节拍（中断里完成编码器更新与电流环输出） |
| TIM12 | 84 MHz | PSC 839 / ARR 99 | 100 kHz 基准，1 kHz 默认 | 蜂鸣器软件 PWM 的定时基准（CH1 内部比较，PA8 由 ISR 翻转） |
| TIM13 | 84 MHz | PSC 83 / ARR 4999 | **1 MHz，5 ms 一拍** | 4 路 PWM 舵机分时软 PWM（CH1 内部比较，引脚 GPIO 直驱） |
| TIM14 | 84 MHz | 1 MHz 计数，ARR 999 | 1 ms | HAL 时基（SysTick 留给 FreeRTOS） |

> 定时器框图见根目录 `定时器框图.png`。

### 5.3 其它外设

| 外设 | 引脚 | 参数 | 用途 |
|---|---|---|---|
| SPI2 | PB13 SCK / PC3 MOSI / 软件 NSS | 2 分频、模式 0、DMA1_S4 | ST7735 LCD（CS=PD12, DC=PD13, RST=PD14, BLK=PD11，160×80，偏移 x=1/y=26） |
| I2C2 | PB10 SCL / PB11 SDA | 400 kHz、DMA1_S2/S7 | IMU（QMI8658，中断 PB12 → EXTI15_10，上升沿） |
| ADC1 | PB0 = ADC1_IN8 | 12bit，DMA2_S0 循环 | 电池电压（100k/10k 分压，×11 还原），VREFINT 用于校准 |
| USB OTG HS | — | USB Host | PS2/游戏手柄 HID、Hiwonder HID |
| CRC | — | 硬件 CRC | 协议校验（`Hiwonder/Misc/checksum.c`） |

### 5.4 DMA 汇总

| 流 | 通道 | 外设 | 方向 | 模式 |
|---|---|---|---|---|
| DMA1_S0 | 4 | UART5_RX | P→M | Normal |
| DMA1_S1 | 4 | USART3_RX | P→M | Circular |
| DMA1_S2 | 7 | I2C2_RX | P→M | Normal |
| DMA1_S3 | 4 | USART3_TX | M→P | Normal |
| DMA1_S4 | 0 | SPI2_TX | M→P | Normal |
| DMA1_S5 | 4 | USART2_RX | P→M | Normal |
| DMA1_S6 | 4 | USART2_TX | M→P | Normal |
| DMA1_S7 | 7 | I2C2_TX | M→P | Normal |
| DMA2_S0 | 0 | ADC1 | P→M | Circular |

---

## 6. RTOS 资源（`freertos.c`）

| 类型 | 名称 | 参数 | 实际实现/使用方 |
|---|---|---|---|
| 任务 | `defaultTask` | 1KB 栈，BelowNormal | `freertos.c`：初始化 USB Host 后空转 |
| 任务 | `imu_task` | 1KB，AboveNormal | `Hiwonder/Portings/imu_porting.c`：QMI8658 初始 + 等信号量读数据（50ms） |
| 任务 | `packet_tx_task` | 1KB，Normal | `packet_porting.c`：串口3 协议发送（信号量+队列+DMA） |
| 任务 | `packet_rx_task` | 1KB，Normal | `packet_porting.c`：串口3 协议解析（ReceiveToIdle DMA） |
| 任务 | `sbus_rx_task` | 1KB，Normal | `sbus_porting.c`：UART5 SBUS 解析 → 通过串口3 上报 |
| 任务 | `gui_task` | **6KB**，Low | **`Hiwonder/System/display_info.c`：240×240 状态屏 UI 与刷新循环**（强符号覆盖 `gui_task_entry`；`ENABLE_LVGL=1` 时冲突，见第 9 节） |
| 任务 | `app_task` | 2KB，Normal | **`Hiwonder/System/app.c`：主业务**（初始化电机/舵机/蜂鸣器，轮询运动队列） |
| 任务 | `bluetooth_task` | 512B，Normal | `bluetooth_porting.c`：UART2 收字符进运动队列、发送队列 |
| 队列 | `packet_tx_queue` | 64 × 指针 | 串口3 待发帧 |
| 队列 | `lvgl_event_queue` | 16 × 32B | GUI 事件（未启用） |
| 队列 | `moving_ctrl_queue` | 32 × char | **遥控指令入口**（手柄/蓝牙 → app_task） |
| 队列 | `bluetooth_tx_queue` | 8 × 8B | 蓝牙上报（电量） |
| 信号量 | `packet_tx_idle` / `packet_rx_not_empty` | 二进制 | 串口3 收发 |
| 信号量 | `IMU_data_ready` | 二进制 | EXTI PB12 → imu_task |
| 信号量 | `sbus_data_ready_01_` | 二进制 | UART5 DMA → sbus 任务 |
| 信号量 | `spi_tx_finished` | 二进制 | LCD SPI（当前用阻塞发送，未使用） |
| 信号量 | `bluetooth_tx_idle` | 二进制 | UART2 发送 |
| 信号量 | `serial_servo_rx_complete` | 二进制 | 串口舵机应答 |
| 定时器 | `button_timer` 30ms / `led_timer` 30ms / `lvgl_timer` 40ms / `buzzer_timer` 30ms / `battery_check_timer` 50ms | 软件定时器 | 仅 **buzzer、battery** 在 `app_task` 中启动；led/button 未启动（初始化函数也未调用）；lvgl 仅在 `ENABLE_LVGL=1` 时启动 |
| 事件组 | `sbus_data_ready_event_` | — | 备用（当前未使用） |

内存：FreeRTOS heap_4（`configTOTAL_HEAP_SIZE=20480`，20KB）；lwmem 管理 CCM 64KB + 静态 RAM 38KB，供所有 `*_init()` 动态创建对象。

---

## 7. 应用层数据流

### 7.1 运动控制链路（核心闭环）

```
遥控输入                      应用逻辑                          底层执行
PS2/游戏手柄(USB HID) ─┐
                       ├─ 字符 'A'..'I'/'J'..'q' ─→ moving_ctrl_queue ─→ app_task
蓝牙(UART2, 9600) ─────┘                                               │
                                                                       ├─ tankblack_control(char)
                                                                       └─ chassis->set_velocity / set_velocity_radius / stop
                                                                             │ 差速运动学 (differential_chassis.c)
                                                                             │ 线速度→轮速 rps（轮径 50mm，履带中心距 150mm）
                                                                             ├─ encoder_motor_set_speed(motors[0/1], rps) 设定 PID 目标
                                                                             └─ TIM7 中断 (10ms)：
                                                                                  encoder_update() 测速
                                                                                  encoder_motor_control() → PID → set_pulse
                                                                                  → HAL_TIM_SET_COMPARE(TIM1 CH1..CH4)
                                                                                  → 电机正反转 PWM（200Hz）
```

- 履带车前/后：`A/E`（±300 mm/s）；左/右：`C/G`（半径 150mm 原地转）；
  斜向：`B/D/F/H`（半径 300mm）；`I` 停；三角/叉/方 调整速度 ±50（限幅 50~450 mm/s）。
- 手柄方向字（`gampad_handle.c`）：`A` 前、`B` 左前、`C` 左、`D` 左后、`E` 后、`F` 右后、`G` 右、`H` 右前、`I` 停；
  右侧摇杆 → 云台 PWM 舵机（`pwm_servos[0]` 与 `[3]`，位置 500~2500 对应 0~180°）。
- 蓝牙：直接把收到的字符压入 `moving_ctrl_queue`，走同一套 `tankblack_control()`。

### 7.2 上位机协议（USART3，`Hiwonder/Misc/packet.c` + `Portings/packet_porting.c`）

- 帧格式：`0xAA 0x55 | function | data_length | data[...] | checksum`（`#pragma pack(1)`，最大 257B 数据）
- 功能号：`SYS=0, LED, BUZZER, MOTOR, PWM_SERVO, BUS_SERVO, KEY, IMU, GAMEPAD, SBUS`
- 接收：`ReceiveToIdle_DMA` 双缓冲 → lwrb FIFO → `packet_rx_task` 状态机解析 → 按 function 查回调
- 发送：`packet_transmit()` 组帧压入 `packet_tx_queue` → `packet_tx_task` 用 DMA 发送
- **注意**：`packet_handle_init()`（注册 LED/BUZZER/MOTOR/舵机回调）在工程中**没有任何调用点**，
  因此上位机下发的电机/舵机控制帧目前不会被执行；串口3 实际只用于向上位机发送
  电量（`PACKET_FUNC_SYS`）和 SBUS 数据（`PACKET_FUNC_SBUS`）。这是本工程最关键的“断点”。

### 7.3 其它链路

- **SBUS**：UART5（100k/9bit/偶校验/2stop，DMA 空闲中断）→ lwrb → 25B 帧同步解析 → 通过 USART3 上报上位机
- **IMU**：QMI8658（I2C2）→ 中断 PB12 → 信号量 → `imu_task` 读加速度/角速度（`packet_transmit` 上报语句当前被注释）
- **电池**：ADC1 DMA 循环 → `battery_check_timer`(50ms) 计算电压 → 1s 一次通过 USART3 上报 + 蓝牙 "VxxxxV"
- **串口舵机**：USART6 + PE7/PE8 方向控制，`serial_servo_porting.c` 维护命令帧与应答
- **显示**：已新增独立的 **240×240 SPI 状态屏（ST7789）** 模块（见 `DISPLAY_240x240.md`）：
  复用 `gui_task`，以 100 ms 周期显示电机/IMU/电池/IO 状态，异常值显示 `NaN`。
  厂家原来的 ST7735 160×80 驱动、LVGL、U8g2 仍保留但未启用（`ENABLE_LVGL 0`，
  `lcds_init()`/`u8g2_init()` 未被调用）。

---

## 8. 双电机履带车（TANKBLACK）关键参数

`Hiwonder/System/app.c`：`set_chassis_type(CHASSIS_TYPE_TANKBLACK)`；
`Hiwonder/Portings/chassis_porting.c`、`Hiwonder/Chassis/chassis.h`、`motors_param.h`：

| 项目 | 值 |
|---|---|
| 底盘 | 差速（`differential_chassis.c`），**轮径 50.0 mm、履带中心距 150.0 mm**（2026-10-30 按实测修正），修正系数 1.0 |
| 电机 | JGB37（减速比 45:1，1980 计数/输出轴圈，PID Kp=40 Ki=2 Kd=2，转速上限 3.0 rps） |
| 电机映射 | 左轮 = `motors[0]`（TIM1_CH3/CH4，编码器 TIM5，方向取反），右轮 = `motors[1]`（TIM1_CH1/CH2，编码器 TIM2） |
| 默认速度 | 300 mm/s（可调 50~450） |
| 原地转向 | `set_velocity_radius(±speed, ±150, true)` → 角速度 = v/r |
| 使能 | `MOTOR_ENABLE` PD3 被配置为输入，固件不驱动（硬件默认使能） |

> 2026-10-30 修正：`chassis_porting.c` 中 `tank_black` 原来误用了 `JETTANK_*`（轮距 203.8 mm）和
> `CHASSIS_TYPE_JETTANK`，现已改为 `TANKBLACK_*`（50 mm/150 mm）与 `CHASSIS_TYPE_TANKBLACK`。
> 本车实测几何：轮半径 25 mm、两条履带中心距 150 mm（外宽 190 mm、内侧间距 110 mm、单条带宽 40 mm、接地长 130 mm）。

---

## 9. 工程状态与风险点（阅读时记录）

1. ~~**链接失败**~~ 已修复：AC6 + LTO + FreeRTOS GNU 端口的 `ldr =常量` 已改为 `movw/movt`（见第 2 节）。
2. **`packet_handle_init()` 未被调用**：ROS 上位机的 MOTOR/LED/BUZZER/舵机指令不生效（见 7.2）。
3. **`TIM7` 中断里有 `printf`**：`encoder_motor.c` 的 `encoder_motor_control()` 每 10ms 打印 `pulse:%f\r\n`，
   而 `printf` 阻塞式走 USART1@115200 → 严重拉长中断时间、影响 PID 周期。量产前应关闭。
   （注：状态屏工作不依赖该打印，但打印会拖慢控制与显示刷新。）
4. **`motor_porting.c` 电机4 编码器初始化笔误**：`HAL_TIM_Encoder_Start(&htim4, ...)` 应为 `&htim3`
   （motor4 编码器是 TIM3，前面 `__HAL_TIM_SET_COUNTER(&htim3, 0)` 也是 TIM3）。
5. ~~**`TANKBLACK` 参数误用 JETTANK 值**~~ 已在 2026-10-30 修正（50 mm / 150 mm，`chassis.h` + `chassis_porting.c`）。
6. **`ENABLE_LVGL=0` 但 LVGL 107 个源文件全在工程里编译**（靠 LTO/段回收剔除），会显著拖慢编译。
7. **文件编码不统一**：`main.c`、`stm32f4xx_it.c` 有损坏的非 ASCII 注释字节；Hiwonder 层为 UTF-8；
   其余 CubeMX 文件为 ASCII。修改前务必按文件确认编码，避免整文件重写破坏注释。
8. **`armclang.bat` 会整体覆盖 `portable/RVDS`**：CubeMX 重新生成工程后执行它会把 GCC 端口复制到 RVDS
   （当前工程已经是这个状态），因此“RVDS 端口”实际是 GNU 语法端口；重新执行 `armclang.bat`
   会**覆盖掉第 2 节里的 `movw/movt` 修复**，需要重新打补丁。
9. **CubeMX 重新生成**会覆盖 `main.c` 中不在 USER CODE 区的代码（`RRC升级脚本` 的 README 已提示），
   重新生成前需先备份自定义内容。
10. **无 git 仓库**（无 `.git`），只有 `Core/*/Backup/*.bak` 与 `RRC升级脚本` 作为参照；改动前建议先复制备份。
11. **冗余/未用资源**：`spi_tx_finished` 信号量、`sbus_data_ready_event_` 事件组、`buttons/leds` 初始化函数、
    `u8g2`、`imu_mpu6050`（已被 QMI8658 取代）、`Core/Src/syscalls.c` 与 `Core/Startup/*.s`（未编译）。
12. **状态屏与 LVGL 互斥**：`display_info.c` 用强符号实现了 `gui_task_entry()`；若以后打开
    `ENABLE_LVGL`（`gui_handle.c` 也提供 `gui_task_entry`）会符号重复，需先移除 `display_info.c`。

---

## 10. 下一步可能涉及的位置（供指令到来时快速定位）

| 目标 | 主要文件 |
|---|---|
| 重新应用 AC6 链接修复（`armclang.bat` 覆盖 port.c 之后） | `Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c`（把两处 `ldr =常量` 改为 `movw/movt`） |
| 状态屏（240×240 ST7789） | `Hiwonder/System/display_info.c`、`display_info.h`、`display_font.h`、`DISPLAY_240x240.md` |
| 上位机协议接入电机控制 | `Hiwonder/System/packet_handle.c`、`Hiwonder/Portings/packet_porting.c`、`Hiwonder/System/app.c` |
| 履带车运动参数/控制 | `Hiwonder/System/app.c`、`Hiwonder/Portings/chassis_porting.c`、`Hiwonder/Chassis/differential_chassis.c`、`Hiwonder/Portings/motors_param.h` |
| 电机底层 PWM/编码器 | `Core/Src/tim.c`、`Core/Src/stm32f4xx_it.c`、`Hiwonder/Portings/motor_porting.c`、`Hiwonder/Peripherals/encoder_motor.c` |
| 时钟/外设重配 | `Core/Src/main.c`、`RosRobotControllerM4.ioc`（CubeMX） |
| 关闭调试打印 | `Hiwonder/Peripherals/encoder_motor.c`、`Hiwonder/Misc/log.h` |

---

## 11. 相对厂家原始工程的修改记录（2026-10-24）

| 文件 | 修改内容 |
|---|---|
| `Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c` | 2 处 naked 汇编的 `ldr =0xE000ED08` / `ldr.w =0xE000ED88` 改为 `movw+movt`，修复 AC6+LTO 链接错误（备份 `port.c.bak`） |
| `Hiwonder/Portings/imu_porting.c` | `imu_task_entry()`：增加 IMU 数据快照（`g_imu_snapshot`）更新；中断等待改为 100 ms 超时轮询兜底（备份 `imu_porting.c.bak`） |
| `Hiwonder/System/display_info.c` | **新增**：ST7789 240×240 驱动 + 状态 UI + `gui_task_entry()` |
| `Hiwonder/System/display_info.h` | **新增**：IMU 快照结构 |
| `Hiwonder/System/display_font.h` | **新增**：自动生成点阵字库（8×16 ASCII + 16×16 中文，50 字） |
| `MDK-ARM/RosRobotControllerM4.uvprojx` | Hiwonder/System 组新增 3 个文件（备份 `RosRobotControllerM4.uvprojx.bak`） |
| `tools/gen_display_font.py`、`tools/preview_display.py`、`tools/display_preview.png` | **新增**：字库生成 / 布局预览工具与预览图 |
| `DISPLAY_240x240.md`、`ARCHITECTURE.md`、`AGENTS.md` | 文档与记忆 |

其他厂家源码保持未修改。构建命令与结果见第 2 节，屏幕说明见 `DISPLAY_240x240.md`。

