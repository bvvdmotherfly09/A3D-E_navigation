# 下位机运动测试说明（RK3588 → STM32F407 UART）

对应程序：`slave_uart_test.py`（纯标准库，无需 pyserial）
协议文档：`slave_computer_logs/HOST_UART.md`（115200 8N1，ASCII 行）

## 1. 本板实际串口拓扑（实测）

| 设备 | USB ID | 驱动 | 节点 |
|---|---|---|---|
| 运动下位机（STM32F407） | `1a86:55d4` CH9102 | cdc_acm | **`/dev/ttyACM0`** |
| GNSS 模块（当前已拔掉） | `1a86:7523` CH340 | ch341 | `/dev/ttyUSB0` |

## 2. 为什么一开始打不开（两个坑）

1. **权限**：`/dev/ttyACM0` 是 `root:dialout 0660`，用户 `cat` 不在 `dialout` 组
   → `PermissionError: [Errno 13] Permission denied`。
2. **brltty 抢设备**：GNSS 用的 CH340(`1a86:7523`) 被 Ubuntu 的盲文点显器服务
   `brltty` 当成 Baum 盲文设备认领，内核日志：
   ```
   ch341-uart converter now attached to ttyUSB0
   usbfs: interface 0 claimed by ch341 while 'brltty' sets config #1
   ch341-uart ttyUSB0: ch341-uart converter now disconnected from ttyUSB0
   ```
   → `/dev/ttyUSB0` 直接消失。

## 3. 一次性修复（必须 sudo，在普通终端里跑）

```bash
cd /home/cat/work_space_A3DE
sudo ./fix_lower_uart.sh          # 串口权限 + 停用/屏蔽 brltty + 重新枚举
```

只想要最少的动作（不装 udev 规则、不改用户组）：

```bash
sudo chmod 666 /dev/ttyACM0       # 立即生效；重新插拔后会失效
```

> DSH 会话内是 `no_new_privs`，代理无法提权，所以这一步必须由你在终端执行。

## 4. 用法

```bash
cd /home/cat/work_space_A3DE

python3 slave_uart_test.py --scan        # 只识别串口（下位机 / GNSS）
python3 slave_uart_test.py               # 完整动作测试（默认 F/B 300 mm、转 90°）
python3 slave_uart_test.py -i            # 交互模式，手动敲命令
python3 slave_uart_test.py --seq "F,300;L,90;R,90;S"
python3 slave_uart_test.py -p /dev/ttyACM0 --dist 500 --angle 45
```

自动测试的 7 个步骤：

1. 等待就绪（`READY`；若上位机开串口比下位机上电晚，用 `?`→`STATUS` 判定就绪）
2. `?` 查询状态
3. `F,300` 前进 → 等 `DONE F`
4. `B,300` 后退 → 等 `DONE B`
5. `L,90` 左转 → 等 `DONE L 90`
6. `R,90` 右转 → 等 `DONE R 90`
7. 实时打断：`F` 持续前进，1 s 后 `R,90`，应**收不到** `DONE F`，只收到 `DONE R 90`

最后总发 `S` 停车；Ctrl-C、异常退出前也会补发 `S`。
正确结束输出类似：

```
==============================================================
测试结果：8/8 项通过
  PASS  等待就绪    未收到 READY，但 '?' 已回复：STATUS ...（说明已就绪）
  ...
==============================================================
```

## 5. 协议速查（下位机回复）

| 回复 | 含义 |
|---|---|
| `READY` / `READY NOYAW` | 就绪；NOYAW 表示 IMU 不可用，转向回退编码器 |
| `OK F 300` / `OK L 90` / `OK STOP` | 指令已接受 |
| `DONE F` / `DONE L 90 [ENC\|TIMEOUT]` | 动作完成；ENC=编码器兜底，TIMEOUT=超时 |
| `WARN YAW fallback encoder` | yaw 不可用，转向改用编码器 |
| `ERR` | 格式错误 |
| `STATUS state=.. yaw=.. ready=.. yawv=.. age=.. dirv=..` | `?` 的回复 |

## 6. 排错

| 现象 | 处理 |
|---|---|
| `串口 /dev/ttyACM0 没有访问权限` | `sudo chmod 666 /dev/ttyACM0` 或跑修复脚本 |
| `--scan` 显示"无应答" | 下位机没上电 / TX-RX 没交叉 / 波特率不是 115200 |
| 转向 `DONE L 90 TIMEOUT` | `STATUS` 里 `yawv=0` 说明 yaw 没就绪，履带打滑或静摩擦大 |
| 收不到 `READY` 但 `?` 有回复 | 正常：固件只在收到第一条指令前补发 READY，程序已兼容 |
| 动作方向与预期相反 | 下位机侧 `tankblack_set_motors()` 的左右电机符号 |
