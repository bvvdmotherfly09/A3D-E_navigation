# GNSS（ATGM336H-5N）接入说明与选型结论

## 1. 结论：不需要写 Linux 驱动

**依据（来自你给的文档 + 本机实测）：**

| 事实 | 来源 |
|---|---|
| UART 是主输出通道，按 **NMEA0183** 协议输出 | 《ATGM336H-5N 用户手册》1.8 输出协议 |
| 波特率范围 4800~115200，**默认 9600**，定位更新率默认 1 Hz（最大 10 Hz） | 同上 规格表 |
| 私有扩展是 **CASIC 文本指令**（`$PCAS01/02/03/04/10`），不是需要驱动的硬件接口 | 《CASIC 多模卫星导航接收机协议规范》 |
| 模块已枚举成 **`/dev/ttyUSB0`**（CH340，内核 `ch341` 驱动），9600 8N1 正常吐语句 | 本机实测 22:04 |

也就是说：**"驱动"这一层内核已经做完了**（CH340→ttyUSB），模块本身就是个"往串口吐 ASCII"的哑设备。
剩下的只是用户态把 NMEA 解出来 —— 这活儿 gpsd 或几十行 Python 就够，**放内核里是反模式**。

## 2. 难度对比

| 方案 | 难度 | 工期 | 值不值得 |
|---|---|---|---|
| 写 Linux 内核驱动 | ★★★★★ 要 tty ldisc / serdev / input 子系统、arm64 交叉编译、模块签名、内核升级后重维护 | 3~7 天 | **完全不值得**，收益为零 |
| GitHub 上 clone 一个"驱动" | ★★★☆☆ 但基本无效：ATGM336H 没有 Linux 驱动，能搜到的是 STM32 HAL / Arduino / 树莓派 pyserial 例程 | 半天白费 | 不适用 |
| **gpsd（apt 装现成）** | ★☆☆☆☆ | 5 分钟 | 标准做法，要长期跑就它 |
| **自写用户态 NMEA 解析** | ★☆☆☆☆ | 已完成 | 零依赖，已交付 `gnss_nmea.py` |
| ROS 2 `nmea_navsat_driver` | ★★☆☆☆ | 10 分钟 | 要接 A3D 导航栈时用 |

> 只有一种情况才需要真驱动：模块走 **USB 直接枚举（非 CH340/CP210x）** 且内核没有 VID/PID，
> 或要精确打时间戳的 **1PPS 内核 PPS 源**。你现在两种都不是。

## 3. 最简单省事的用法（已实测）

### 3.1 先验证串口有数据

```bash
stty -F /dev/ttyUSB0 9600 raw -echo && cat /dev/ttyUSB0
# 应看到 $GNGGA / $GNRMC / $GPGSV / $BDGSV / $GLGSV / $GPTXT ...  （Ctrl-C 退出）
```

### 3.2 用我写的工具（零依赖，推荐日常看状态）

```bash
cd /home/cat/work_space_A3DE
python3 gnss_nmea.py              # 实时刷新表格
python3 gnss_nmea.py --once       # 打一次快照
python3 gnss_nmea.py --json --once  # 机器可读，接别的程序用
python3 gnss_nmea.py --raw        # 原样看 NMEA
python3 gnss_nmea.py --rate 5     # 设 5 Hz（$PCAS02,200，写入模块，掉电保存）
python3 gnss_nmea.py --set-baud 115200   # 改模块波特率（$PCAS01,5）
python3 gnss_nmea.py --cold-start        # 冷启动（$PCAS10,2）
```

`--rate/--set-baud/--cold-start` 发送的 `$PCASxx` 指令校验和已按协议规范核对
（`$PCAS02,1000*2E`、`$PCAS01,1*1D` 与手册示例一致）。

### 3.3 想要"标准驱动"就用 gpsd

```bash
sudo apt install -y gpsd gpsd-clients
sudo gpsd -n /dev/ttyUSB0 -F /var/run/gpsd.sock
cgps -s        # 或 gpsmon；其它程序用 socket / gpsd python 客户端取数
```

### 3.4 要进 ROS 2（你的 A3D 栈）

```bash
sudo apt install -y ros-humble-nmea-navsat-driver
source /opt/ros/humble/setup.bash
ros2 run nmea_navsat_driver nmea_serial_driver --ros-args -p port:=/dev/ttyUSB0 -p baud:=9600
# 发布 /fix (sensor_msgs/NavSatFix)、/vel、/heading
```

## 4. 当前实测状态：链路 OK，但**没有定位**

```
$GNGGA,,,,,,0,00,25.5,,,,,,*64      <- fix quality = 0（无定位）
$GNRMC,,V,...                        <- 状态 V（无效）
$GPTXT,01,01,01,ANTENNA OK*35        <- 天线检测正常
$GLGSV ... 87(35)                    <- 只偶尔看到 1~2 颗（GLONASS 87、BD 45）
```

- 可见卫星 0~2 颗，定位需要 **≥4 颗** → 不是驱动问题，是**天线看不到天**。
- 处理：天线（有源）贴到窗外/车顶/空旷处，尽量放在金属平面上（地平面），
  冷启动 TTFF 约 32 s，实际室内常常几分钟都出不来。
- 一旦 `fix_quality` 变成 1/4/5，`gnss_nmea.py` 会自动打印经纬度、高度、速度、航向。

## 5. 交付文件

| 文件 | 说明 |
|---|---|
| `gnss_nmea.py` | NMEA 读取/配置工具，纯标准库 |
| `slave_uart_test.py` | 下位机运动测试（已验证 8/8） |
| `fix_lower_uart.sh` | 串口权限 + brltty 抢 CH340 的一次性修复 |
| `UART_TEST.md` | 下位机串口/协议测试说明 |
| `.gnss_doc_txt/` | 你给的 5 个 PDF 的文本抽取结果（方便 grep 协议细节） |
