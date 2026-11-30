# UART1 上位机通信说明（TTL Type-C，115200 8N1）

> 下位机：STM32F407 RRC 主控板；UART1 通过板载 TTL 模块的 Type-C 口接上位机 USB。
> 协议：ASCII 行，命令以 `\n` 或 `\r\n` 结尾；新指令会立即打断当前动作。

## 1. 串口参数

| 项 | 值 |
|---|---|
| 串口 | UART1 |
| 波特率 | **115200** |
| 数据位/停止位/校验 | 8 / 1 / None |
| 流控 | 无 |
| 电平 | TTL（经板载 USB-TTL 模块） |

**Windows 端口号**：插上后打开“设备管理器 → 端口(COM 和 LPT)”，会看到一个
`USB-SERIAL CH340 (COMx)`（或 CP210x 等）设备。**这块板子之前在你电脑上枚举为 `COM5`**；
如果换 USB 口/重新插拔后编号变化，以括号里的 `COMx` 为准，程序里改成实际端口即可。

## 2. 命令

| 命令 | 含义 | 说明 |
|---|---|---|
| `F` | 前进（一直走） | 直到新指令或 `S`；速度 250 mm/s |
| `F,<mm>` | 前进指定距离 | 例如 `F,1000` 前进 1 m 后自动停 |
| `B` | 后退（一直走） | 直到新指令或 `S` |
| `B,<mm>` | 后退指定距离 | 例如 `B,500` |
| `L,<deg>` | 原地左转 n 度 | 相对**本次转向指令开始时的 yaw** |
| `R,<deg>` | 原地右转 n 度 | 例如 `R,90` |
| `V,<l>,<r>` | 直接设定左右履带转速 | 单位 **rps**（转/秒），前进为正；例如 `V,1.0,-1.0` |
| `T` | 读电机遥测 | 返回 `TELEM l=... r=... sl=... sr=... lp=... rp=...` |
| `S` | 立即停车 | 任何动作中都可打断 |
| `?` | 查询状态 | 返回 `STATUS ...` |

- 命令大小写均可；分隔符可以是 `,` 或空格。
- `L/R` 不带角度时默认 90°。
- `F/B` 不带距离表示持续运动；带距离则用编码器里程闭环停车（最大 10 m）。
- `V` 直接写左右电机的速度环目标（左履带物理前进 = 左电机负 rps，与内部 `tankblack_set_motors` 一致）。
  命令分辨率 **0.001 rps**（四舍五入到 0.001），电机自身按 `rps_limit`（JGB37 为 3.0 rps）限幅；
  60 s 无新指令自动停车。实际低速受编码器量化/静摩擦限制，可靠最小约 0.10 rps，详见 `README.md` 第 2.2 节。

## 3. 回复

| 回复 | 含义 |
|---|---|
| `READY` | 上电初始化完成（IMU yaw 校准好了），可以发命令；第一条命令前每 2 s 补发一次 |
| `READY NOYAW` | IMU 异常（8 s 未就绪）；可前进/后退，转向会自动回退编码器差速 |
| `OK F 1000` | 已接受前进 1000 mm |
| `OK L 90` | 已接受左转 90° |
| `OK V 1.000 -1.000` | 已接受左右履带转速 rps |
| `TELEM l=+0.512 r=+0.498 sl=+1.000 sr=+1.000 lp=123 rp=118` | `T` 的回复：实测/目标 rps、PWM |
| `OK STOP` | 已停车 |
| `DONE F` / `DONE B` | 前进/后退完成 |
| `DONE V TIMEOUT` | 直接转速模式 60 s 无新指令，自动停车 |
| `DONE L 90` / `DONE R 90` | yaw 闭环转向完成 |
| `DONE L 90 ENC` | yaw 不可用时编码器兜底转向完成 |
| `WARN YAW fallback encoder` | 探针失败/yaw 不可用，自动改用编码器转向 |
| `DONE L TIMEOUT` | 转向超时（15 s） |
| `ERR` | 命令格式错误 |
| `STATUS state=x yaw=y ready=x yawv=x age=x dirv=x` | `?` 的回复（yawv=0 表示 yaw 未就绪） |

> 上电时还会看到 `qmi8658_init success` 等启动打印；上位机解析时**只处理
> `READY/OK/DONE/ERR/STATUS` 开头的行**即可。

## 4. 实时打断规则

- 主循环 10 ms 轮询 UART1；新命令解析后立即 `chassis->stop()`，再按新命令执行。
- 例如正在 `F` 时收到 `R,90`：立即停止前进并开始右转；转向未完成时收到 `F`：立即停止转向并前进。
- 正在执行的动作被新指令打断时，**不会**再补发旧动作的 `DONE`，只回复新指令的 `OK`。
- 上电后请**先等 `READY` 再发命令**；`READY` 之前发送的最后一条命令会保留到 `READY` 后执行。
  如果串口打开得比较晚、没看到 `READY`，直接发 `?` 或动作命令即可（此时已就绪）。

## 5. 上位机示例（Python + pyserial）

```python
import serial, time

ser = serial.Serial('COM5', 115200, timeout=0.2)  # 改成实际 COMx
time.sleep(0.2)

# 等 READY（跳过启动打印）
while True:
    line = ser.readline().decode(errors='ignore').strip()
    if line:
        print('RX:', line)
    if line == 'READY':
        break

def send(cmd):
    print('TX:', cmd)
    ser.write((cmd + '\n').encode())

send('F,1000')      # 前进 1 m
time.sleep(1.0)
send('L,90')        # 实时打断：改左转 90°
time.sleep(3.0)
send('S')           # 停车
```

## 6. 测试步骤

1. 用 Type-C 线把板子 TTL 口接电脑 USB；
2. 设备管理器确认端口（如 `USB-SERIAL CH340 (COM5)`）；
3. 打开串口助手（115200 8N1），等 `READY`；
4. 依次发送 `F,500`、`L,90`、`R,90`、`S`，观察小车动作与 `OK/DONE` 回复；
5. 测实时打断：发 `F` 后 1 s 内发 `R,90`，小车应立即停止前进并转向。

## 7. 代码位置

| 文件 | 内容 |
|---|---|
| `Hiwonder/System/app.c` | UART1 RX 中断/环形缓冲、命令解析、动作状态机（`host_*`） |
| `Hiwonder/Portings/imu_porting.c` | yaw 零偏校准 + 梯形积分，供转向闭环使用 |
| `Hiwonder/System/display_info.h` | 快照里的 `yaw_deg/yaw_valid` 等 |
| `Core/Src/usart.c` | UART1 硬件初始化（115200 8N1，PA9/PA10） |
