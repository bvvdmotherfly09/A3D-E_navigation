# RK3588 上位机集成：下位机串口 + GNSS + Web UI

本目录是在 **RK3588 (Ubuntu 22.04 / lubancat)** 上完成的上位机侧集成工作，
包括：STM32F407 下位机运动控制测试、ATGM336H-5N GNSS 读取、以及浏览器监视界面。

## 硬件拓扑（实测）

| 设备 | USB ID | 驱动 | 节点 | 参数 |
|---|---|---|---|---|
| 运动下位机 STM32F407 | `1a86:55d4` CH9102 | `cdc_acm` | `/dev/ttyACM0` | 115200 8N1，ASCII 行协议 |
| GNSS ATGM336H-5N | `1a86:7523` CH340 | `ch341` | `/dev/ttyUSB0` | 9600 8N1，NMEA0183 |
| MID360s 激光雷达 | 以太网 | — | eth0 | 雷达 `192.168.1.176`，主机 `192.168.1.5/32` |
| 开发板自身 | — | — | wlan0 | 192.168.1.1xx（DHCP） |

协议文档见 `slave_computer_logs/HOST_UART.md`（下位机）与
`/home/cat/Documents/通信协议&技术参数&模型图纸/`（GNSS 厂商 PDF）。

## 文件

| 文件 | 说明 |
|---|---|
| `web_ui.py` | **简易本地 Web UI**（单文件）：GNSS + 底盘 + MID360s 雷达，浏览器看页面。推荐入口 |
| `slave_uart_test.py` | 下位机运动测试：自动识别串口 + 8 项动作测试（前进/后退/左右转/实时打断/停车） |
| `gnss_nmea.py` | GNSS NMEA 读取与配置工具（`$PCAS01/02/10` 波特率/更新率/冷启动） |
| `webui_pc.py` | **PC 端网页 + 紧急停机**：接收板子推送的数据，红色按钮一键停车 |
| `start_hotspot.sh` | 板子开/关 WiFi 热点（SSID `A3D-ROBOT` / 密码 `a3d12345`，板子 10.42.0.1） |
| `board_web_client.py` | 进阶：采集并**经 SSH 推送**到电脑（温度/负载/内存/WiFi/卫星趋势） |
| `pc_web_ui.py` | 进阶：电脑侧接收端 + Web UI（SSH stdin 或 HTTP 推送） |
| `fix_lower_uart.sh` | 环境修复（需 sudo）：串口 0666 权限、`dialout` 组、避开 brltty 抢占 CH340 |
| `UART_TEST.md` | 下位机串口/协议测试说明 |
| `GNSS_README.md` | GNSS 选型结论（不需要写驱动）与用法 |
| `WEB_UI.md` | Web UI 说明（含开机自启、SSH 模式、排错） |

## 热点 + PC 显示（含紧急停机）

```bash
# PC: 先拷脚本并运行（开热点后板子就不在原局域网了，所以这步要先做）
scp cat@<板子IP>:/path/tools/webui_pc.py . && python3 webui_pc.py   # 打印本机 IP
# 板子: 开热点（会断开板子原 WiFi，SSH 会掉）
sudo ./start_hotspot.sh            # SSID=A3D-ROBOT 密码=a3d12345 板子=10.42.0.1
# PC: 连上 A3D-ROBOT，然后板子推送
python3 web_ui.py --push-to http://<PC的10.42.0.x>:8099/push
```

紧急停机：PC 页面红色按钮 → `POST /estop` → PC 转发到板子 `http://<板子>:<端口>/estop`
→ 板子立即给底盘发 `S`。实测回复 `OK STOP`，底盘 `state=0`。

## 快速开始

```bash
# 0) 一次性修好串口权限（需要 sudo）
sudo ./fix_lower_uart.sh

# 1) 最简单：板子自己开网页
python3 web_ui.py                 # 浏览器开 http://192.168.1.105:8080/

# 2) 下位机运动测试（车轮架空！）
python3 slave_uart_test.py --scan
python3 slave_uart_test.py

# 3) GNSS
python3 gnss_nmea.py --once
python3 gnss_nmea.py              # 实时表格

# 4) 进阶：板子 SSH 推给电脑，电脑浏览器看 http://localhost:8099/
python3 board_web_client.py --setup-key --ssh-host <电脑IP>   # 首次
python3 board_web_client.py --mode ssh --ssh-host <电脑IP>
```

## 关键技术结论

1. **下位机协议**：ASCII 行，`F/B/L/R/S/?`，回复 `READY/OK/DONE/ERR/STATUS`。
   实时打断由固件保证：新指令立即 `stop()`，被打断的动作不补发 `DONE`。
2. **上位机开串口比下位机上电晚时收不到 `READY`**（固件只在第一条指令前补发），
   程序已改为「`?` 能回 `STATUS` 即视为就绪」。
3. **悬空状态转向必然回退编码器**（`WARN YAW fallback encoder` / `DONE L 90 ENC`）：
   轮子空转、车体不受反力矩，IMU 测不到 yaw 变化，方向探针必然失败 —— 这是预期行为，
   不是故障。验证 IMU yaw 要用「手转车体 + 实时 yaw 监视」的方式。
4. **GNSS 不需要 Linux 驱动**：ATGM336H-5N 是 UART + NMEA0183 的哑设备，
   内核侧 `ch341 → /dev/ttyUSB0` 已完成，缺的只是用户态解析。写内核驱动或 clone
   GitHub「驱动」都是错误方向。
5. **两个环境坑**（已解决）：
   - `/dev/ttyACM0` 是 `root:dialout 0660`，普通用户不在 `dialout` 组 → `Permission denied`；
   - Ubuntu 的 `brltty` 把 CH340(`1a86:7523`) 当盲文点显器抢走 → `/dev/ttyUSB0` 消失。

## 实测状态（2026-11-08 / 11-10）

- 雷达：`/livox/lidar` 10.0 Hz（`livox_ros_driver2/CustomMsg`，约 400 KB/帧）、`/livox/imu` 200 Hz
- 三路同屏：浏览器实测「定位/卫星、state/yaw、点云 10.0 Hz + IMU 200 Hz」均正确渲染

## 实测状态（2026-11-08）

- 下位机：`slave_uart_test.py` **8/8 通过**（含实时打断、`S` 停车）
- GNSS：9600 8N1 稳定 1 Hz 输出 10 类语句，`$GPTXT ... ANTENNA OK`；
  室内可见卫星 0~2 颗，**未定位**（`fix_quality=0`），需天线露天摆放
- Web UI：`curl` + headless Chromium `--dump-dom` 双重验证，字段渲染正确
- 环境：CPU 44~61 ℃、WiFi RSSI -41~-44 dBm
