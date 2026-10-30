# 240x240 SPI 状态屏（ST7789）使用说明

> 目标：在 RRC 的 display 接口上点亮 240×240 SPI 屏，持续显示小车基本信息（电机、IMU、电池、IO 等），
> 异常/无效数值统一显示 `NaN`。

## 1. 显示效果

![status screen preview](tools/display_preview.png)

（这是按 1:1 布局渲染的示意图，实际字体为程序内嵌的 8×16 ASCII + 16×16 宋体点阵。）

```
RRC-M4 履带车                      ← 标题栏（蓝底白字）
电机左 目标 +1.23 rps
电机左 实际 +1.20 rps
电机左 脉宽 +0456
电机左 编码 +000123456
电机右 目标 +1.23 rps
电机右 实际 NaN rps                ← 异常值红色 NaN
电机右 脉宽 NaN
电机右 编码 +000123456
加速度 +0.12 +0.05 +9.81
陀螺仪 +0.012 +0.023 -0.034
电池 12.34 V
使能 0 键1 0 键2 0
状态 异常(2)
运行 00:12:34
```

- 刷新周期约 30 ms 延时 + 一帧发送时间（整屏约 90 ms @10.5 MHz），实际约 7~8 Hz，循环刷新不会停止（`gui_task`，Low 优先级）。
- 上电先做红/绿/蓝/白纯色自检（约 1.2 s），用于确认接线和驱动 IC 是否正常，随后进入状态页。

## 2. 硬件连接（实际接线：7 pin 模块，无 CS）

| 信号 | 引脚 | 说明 |
|---|---|---|
| SCL | **PB13** | SPI2_SCK（10.5 MHz，**SPI 模式 3：CPOL=1 / CPHA=1**） |
| SDA | **PC3** | SPI2_MOSI |
| RES | **PD14** | 复位（低有效） |
| DC | **PD13** | 数据/命令选择 |
| BLK | **PD12** | 背光（高电平点亮，**必须恒高**） |
| VCC/GND | 3.3V/GND | 模块供电 |
| CS | 无 | 模块内部已接地，代码不做片选 |

> ⚠️ **与厂家 160×80 ST7735 屏不同**：厂家屏是 `PD12=CS`、`PD11=BLK`；本 240×240 屏是
> `PD12=BLK`、`PD11` 悬空、`PD14=RES`、`PD13=DC`。**如果沿用原厂定义把 PD12 当 CS 去翻转，
> 实际是在通断背光，现象就是“屏幕全屏闪烁但无图像”**（第一版固件即因此现象）。
> 现在代码已改为：PD12 恒高（背光常亮）、无 CS 操作。
>
> 引脚/SPI 速率都在 `Hiwonder/System/display_info.c` 开头集中定义：
> `LCD_PIN_RES_*`、`LCD_PIN_DC_*`、`LCD_PIN_BLK_*`、`LCD_SPI_PRESCALER`。

## 3. 各字段来源与 NaN 规则

| 显示项 | 数据来源 | 判定为 NaN 的条件 |
|---|---|---|
| 电机左/右 目标 | `motors[0/1]->pid_controller.set_point` | 电机对象未创建；`NaN/Inf`；绝对值 > 20 rps |
| 电机左/右 实际 | `motors[0/1]->rps` | 同上 |
| 电机左/右 脉宽 | `motors[0/1]->current_pulse` | 电机未创建；绝对值 > 1500（PWM 限幅 ±1000） |
| 电机左/右 编码 | `motors[0/1]->counter` | 电机未创建 |
| 加速度 | `g_imu_snapshot.accel[3]`（m/s²） | IMU 初始化失败；数据超过 2 s 未更新；`NaN/Inf`；绝对值 > 200 |
| 陀螺仪 | `g_imu_snapshot.gyro[3]`（rad/s） | 同上，绝对值 > 100 |
| 电池 | `battery_volt`（V） | 不在 5.0 ~ 30.0 V（含上电未采样时的 0 V） |
| 使能/键1/键2 | `MOTOR_ENABLE`(PD3)、`KEY1`(PE1)、`KEY2`(PE0) | 不显示 NaN（IO 只有 0/1） |
| 状态 | 上面各项的 NaN 计数 | 电机未初始化时显示「启动中」；全部有效显示「正常」；否则「异常(n)」 |
| 运行 | `HAL_GetTick()` | 永远有效，格式 `时:分:秒` |

> IMU 快照由 `imu_task` 维护：初始化成功才置 `valid=1`；优先使用数据就绪中断（PB12/EXTI），
> 若中断一直没来则退化为 100 ms 轮询，因此即使 INT 未接线，只要 I2C 正常仍能显示数据。

## 4. 代码位置与实现方式

| 文件 | 作用 |
|---|---|
| `Hiwonder/System/display_info.c` | ST7789 驱动 + 界面渲染 + 任务入口（强符号 `gui_task_entry`） |
| `Hiwonder/System/display_info.h` | IMU 数据快照结构 `ImuSnapshotTypeDef` / `g_imu_snapshot` |
| `Hiwonder/System/display_font.h` | 自动生成的点阵字库（95 个 ASCII 8×16 + 50 个中文 16×16） |
| `Hiwonder/Portings/imu_porting.c` | 增加 IMU 快照更新（`imu_task` 内） |
| `tools/gen_display_font.py` | 字库生成脚本（改中文标签后重新运行） |
| `tools/preview_display.py` | 生成上面的布局预览图 |

实现要点：

- **不新增 RTOS 任务**：直接复用 `Core/Src/freertos.c` 中已创建的 `gui_task`
  （6 KB 栈、Low 优先级），用强符号覆盖 `gui_task_entry()`，因此不需要改 CubeMX 文件。
- 每行 240×16 像素先在 7.68 KB 的静态缓冲（`s_line_buf`）里绘制，再按窗口一次性 SPI 发送；
  一帧 15 行 = 整屏 240×240，约 90 ms（SPI 10.5 MHz），实际刷新约 7~8 Hz。
- 屏幕分辨率/行数：`LCD_WIDTH/LCD_HEIGHT/LCD_LINE_HEIGHT/UI_REFRESH_MS` 在文件开头。
- 字体：`display_font.h` 由脚本生成，`draw_text()` 按 UTF-8 逐个码点查表；
  未收录的中文字符会留空（不会死机）。

## 5. 需要调整时

| 需求 | 修改位置 |
|---|---|
| 驱动 IC 不是 ST7789（如 GC9A01 圆屏） | 替换 `display_info.c: lcd_init()` 的初始化序列（其余绘图代码不用动） |
| 颜色反相（黑底变白底） | `lcd_init()` 中 `lcd_cmd(0x21)` 改成 `lcd_cmd(0x20)` |
| 画面旋转 | `lcd_init()` 中 `MADCTL` 参数：0x00 / 0x60 / 0xC0 / 0xA0 |
| 240×240 但实际可视区有偏移 | 在 `lcd_set_window()` 里给 x/y 加偏移（部分 240×320 面板才需要） |
| 刷新太快/太慢 | `UI_REFRESH_MS` |
| SPI 速率（线长/干扰时降低） | `LCD_SPI_PRESCALER`：2→21 MHz，4→10.5 MHz（默认），8→5.25 MHz |
| 增加/修改中文标签 | 修改 `tools/gen_display_font.py` 的 `CJK_CHARS` 后重新生成，再改 `display_info.c` 的文本 |
| 回到厂家原显示方案（ST7735 160×80 / LVGL） | 从 Keil 工程移除 `display_info.c`（或改名不参与编译）即可恢复 weak 的 `gui_task_entry` |

> 注意：`ENABLE_LVGL` 仍为 0。若以后启用 LVGL（`Hiwonder/System/gui_handle.c` 会提供另一个
> `gui_task_entry`），需要先移除/改名 `display_info.c`，否则符号重复。

## 6. 构建与烧录

- **Keil GUI**：打开 `MDK-ARM/RosRobotControllerM4.uvprojx` → Rebuild → ST-Link/J-Link 下载（工程自带 `ros_robot_controller_m4.jflash`）。
- **命令行（当前会话环境专用）**：本会话里 uVision 的 `UV4.exe -b` 会崩溃（Windows BEX 0xc0000409，
  与工程无关），改用脚本直接调 armclang/armlink 构建：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\build_fw.ps1
```

  脚本会用 UV4 上次生成的链接参数（`MDK-ARM/RosRobotControllerM4/RosRobotControllerM4.lnp`）链接，
  并调用 fromelf 生成 hex；改动了别的 `.c` 时把文件加入脚本里的 `$srcFiles/$objFiles` 即可。
- 产物：`MDK-ARM/RosRobotControllerM4/RosRobotControllerM4.hex`、`.axf`
- 最近一次构建：Code ≈ 133 KB、RO ≈ 7 KB、ZI ≈ 104 KB（SRAM 余量约 12 KB）

## 7. 排障

| 现象 | 可能原因 |
|---|---|
| **全屏闪烁、背光时亮时灭、无图像** | 把 `PD12` 当片选翻转了（该脚实际是 BLK 背光）。第一版固件就是这个问题，现已改为 PD12 恒高、无 CS |
| 背光常亮、无任何颜色/图像 | 数据没到屏：见第 9 节诊断固件与硬件检查 |
| 全黑，连自检颜色都没有 | 背光/供电；RES/DC 接线；SPI2 引脚是否真的是 PB13/PC3；模块驱动 IC 不是 ST7789 |
| 有背光但纯白 | 初始化序列不匹配（驱动 IC 不同）或 RES 未接 |
| 花屏/错位 | SPI 速率过高（`LCD_SPI_PRESCALER` 改大，如 8）、或面板需要偏移 |
| 颜色反了 | 打开/关闭 `INVON`（见上表） |
| 文字显示成方块/空白 | 中文标签未收录（重新生成字库） |
| 数值一直是 NaN | 对应模块没工作：先看串口 1（115200）日志，如 `qmi8658_init fail` 表示 IMU I2C 失败 |

## 8. 诊断固件与结果（2026-10-24 17:15 版）

为定位“背光常亮但无图像”，曾用诊断固件（`display_info.c` 顶部宏）：

```c
#define DISP_DEBUG_LOG        1   /* 串口1(115200) 打印初始化进度 */
#define DISP_DIAG_TRY_CONFIGS 1   /* 上电依次尝试 4 种配置，各刷一种专属颜色 */
```

上电时序：板载 LED（PE10，低电平亮）快闪 3 次 + 0.5 s 心跳；然后依次尝试：

| 顺序 | 配置 | 测试颜色 |
|---|---|---|
| A | DC=PD13、RES=PD14、SPI 模式 0 | 红 |
| B | DC=PD13、RES=PD14、SPI 模式 3 | 绿 |
| C | DC=PD14、RES=PD13、SPI 模式 0 | 蓝 |
| D | DC=PD14、RES=PD13、SPI 模式 3 | 白 |

**实测结果（2026-10-24 17:26，COM5 日志 + 观察）**：

- LED 快闪 3 次并持续心跳 → 程序/任务正常；
- 4 种配置全部执行，`spi_err=0`；
- **只有 B（SPI 模式 3）显示出绿色，A/C/D 均无显示**。

→ 结论：**模块和接线都正常，问题是这块 ST7789 模块必须使用 SPI 模式 3（CPOL=1 / CPHA=1）**。
模式已固化到 `LCD_SPI_CPOL/LCD_SPI_CPHA`，诊断宏已关闭（`DISP_DIAG_TRY_CONFIGS 0`）。
以后默认上电：红→绿→蓝→白自检（各 0.5 s）→ 状态页。

> 若以后换用别的屏/线长导致不稳定，可把 `LCD_SPI_PRESCALER` 改大（8→5.25 MHz）再试。

## 9. 硬件排查清单（判断是否模块/接线问题）

ST7789 数据手册只支持 **8080/6800 并口、3 线/4 线 SPI**，**不支持 I2C**。模块上标 `SCL/SDA` 的
通常是 SPI 的 `SCK/MOSI`（有 DC 引脚就说明是 4 线 SPI）。如果卖家页面确实写 I2C，请发一下型号/链接确认。

按顺序检查：

1. **模块引脚数**：如果是 8 脚（GND VCC SCL SDA RES DC **CS** BLK），CS 必须接 GND 或接到板上 PD11
   （本固件会把 PD11 拉低当作 CS）。CS 悬空会导致 SPI 写入被忽略——现象正好是“背光常亮、无图像”。
2. **通断**：万用表逐一测 模块 SCL↔PB13、SDA↔PC3、RES↔PD14、DC↔PD13、BLK↔PD12、VCC/GND。
3. **电压**：上电后 VCC=3.3 V、BLK=3.3 V；运行几秒后 RES≈3.3 V、DC≈3.3 V；SCL 空闲≈0 V（模式 0）。
4. **交叉验证（最关键）**：把这块屏接到 ESP32/Arduino，用 Adafruit ST7789 库跑一次。
   - 别的板子也点不亮 → 模块本身问题（可能损坏/不是 ST7789）。
   - 别的板子能点亮 → 我们板子的信号/接线问题（模块没坏）。
5. 也可临时换回厂家 160×80 ST7735 屏验证 SPI2 引脚本身是否正常（注意它 BLK 在 PD11、CS 在 PD12）。

> 就目前现象（背光受控、能亮）判断：**模块供电与背光基本正常，硬件损坏概率不高**；
> 更可能是 数据/片选/DC/RES 接线或模块接口不匹配。用第 4 条交叉验证可以给出确定结论。
