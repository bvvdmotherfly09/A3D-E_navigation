# Web 监视界面

## 0. 最简单：单文件本地版 `web_ui.py`（推荐先用这个）

板子自己读串口、自己开页面，浏览器直接访问，**不需要 SSH、电脑上也不用跑任何东西**：

```bash
cd /home/cat/work_space_A3DE
python3 web_ui.py                # 会打印 http://192.168.1.105:8080/
# 电脑浏览器（同一 WiFi）打开上面这个地址
```

- 单文件、零依赖，页面每秒刷新
- 同时看 **GNSS**（定位/卫星/经纬度/海拔/速度/天线）和 **下位机底盘**（state/yaw/ready/yawv）
- 串口没插不影响页面：显示"未连接"，每 5 s 自动重试
- 参数：`--port 8080`、`--no-gnss`、`--no-chassis`、`--gnss-port`、`--chassis-port`
- 数据接口：`GET /data`（JSON，方便别的程序取）
- 注意：同一串口同时只能被一个进程打开，别和 `gnss_nmea.py` / `slave_uart_test.py` 同时跑

开机自启（用户级，不需要 sudo）：

```ini
# ~/.config/systemd/user/a3d-webui.service
[Unit]
Description=A3D simple web ui
After=network-online.target
[Service]
WorkingDirectory=/home/cat/work_space_A3DE
ExecStart=/usr/bin/python3 /home/cat/work_space_A3DE/web_ui.py --port 8080
Restart=always
RestartSec=5
[Install]
WantedBy=default.target
```

```bash
systemctl --user daemon-reload && systemctl --user enable --now a3d-webui
loginctl enable-linger cat     # 不登录也开机自启
```

---

## 1. 进阶（可选）：板子 SSH 推给电脑

> 下面这套 `board_web_client.py` + `pc_web_ui.py` 是功能更全的版本（SSH 推送、温度/负载/WiFi、
> 卫星趋势图、日志）。不需要就直接忽略，只用上面的 `web_ui.py`。

```
┌──────────── 开发板 lubancat 192.168.1.105 ────────────┐        ┌──── 电脑 (同一 WiFi) ────┐
│ board_web_client.py                                  │        │ pc_web_ui.py             │
│   ├─ /dev/ttyUSB0 9600  → ATGM336H-5N (NMEA)         │  ssh   │   ├─ 收 JSON（stdin）     │
│   ├─ /dev/ttyACM0 115200→ STM32 底盘 (STATUS)        │ ─────► │   ├─ HTTP :8099          │
│   └─ /proc, /sys        → 温度/负载/内存/WiFi        │ 管道   │   └─ 网页 /              │
│   （板子主动发起 SSH，电脑不用开任何入站端口）        │        │ 浏览器 http://localhost:8099 │
└──────────────────────────────────────────────────────┘        └──────────────────────────┘
```

零依赖（只用 Python 3 标准库），两个文件：`board_web_client.py`（板子侧）、`pc_web_ui.py`（电脑侧）。

## 2. 三种跑法，按省事程度排序

### A. 完全不用 SSH：板子自己开页面（最省事）

```bash
cd /home/cat/work_space_A3DE
python3 board_web_client.py --mode local
# 板子会打印：http://192.168.1.105:8099/
# 电脑浏览器（同一 WiFi）直接访问这个地址
```

### B. 板子 SSH 推给电脑（你要的方式）

电脑上什么都不用装，只要开着 `sshd`：

```bash
# ① 首次：生成密钥，并把公钥装到电脑（输一次电脑密码）
python3 board_web_client.py --setup-key --ssh-host 192.168.1.50
#    然后照打印出来的 ssh-copy-id 命令执行一次

# ② 启动采集并推送（会自动 scp 部署 pc_web_ui.py 到电脑 ~/.a3d_web/）
python3 board_web_client.py --mode ssh --ssh-host 192.168.1.50 --ssh-user cat
```

然后在**电脑**上打开 <http://localhost:8099/>。

### C. 不用 SSH，板子 HTTP 推给电脑

```bash
# 电脑上先起服务
python3 pc_web_ui.py --port 8099
# 板子上推
python3 board_web_client.py --mode http --url http://192.168.1.50:8099/push
```

> 先看命令长什么样：加 `--dry-run` 只打印将执行的 scp/ssh 命令。

## 2. 板子侧参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--mode` | `ssh` | `ssh` / `http` / `stdout` / `local` |
| `--ssh-host` | — | 电脑 IP 或主机名 |
| `--ssh-user` | 当前用户 | 电脑用户名 |
| `--ssh-port` | 22 | |
| `--ssh-key` | `~/.ssh/id_ed25519` | 私钥（不存在则用默认身份） |
| `--remote-port` | 8099 | 电脑网页端口 |
| `--remote-dir` | `~/.a3d_web` | 电脑上放脚本的目录 |
| `--no-deploy` | 关 | 不自动 scp（电脑上已经放好脚本时用） |
| `--gnss-port/--gnss-baud` | `/dev/ttyUSB0` / 9600 | ATGM336H-5N |
| `--chassis-port/--chassis-baud` | `/dev/ttyACM0` / 115200 | STM32 底盘 |
| `--no-gnss` / `--no-chassis` | 关 | 只采一路 |
| `--interval` | 1.0 | 采样周期（秒） |
| `--seconds` / `--once` | 0 / 关 | 限时或只发一包 |
| `--setup-key` | — | 生成密钥并提示 `ssh-copy-id` |

`--mode stdout` 可以自己接管道（JSON 行，已保证不混入日志）：

```bash
python3 board_web_client.py --mode stdout | ssh cat@192.168.1.50 'python3 -u ~/pc_web_ui.py --stdin'
```

## 3. 页面内容

| 卡片 | 字段 |
|---|---|
| GNSS 定位 | 定位状态（未定位/单点/差分/RTK 固定/浮点）、可见/用于定位卫星数、经纬度、海拔+HDOP、速度+航向、UTC+天线状态 |
| 下位机底盘 | `state`、`yaw`、`ready/yawv`、原始 `STATUS` 行 |
| 开发板 | CPU 温度（>65 黄 >80 红）、负载 1/5/15m、内存占用、WiFi RSSI、运行时长 |
| 卫星数趋势 | 最近 60 包的可见卫星数柱状图（≥4 变绿） |
| 日志 | 服务端收发日志 + 板子上报的 `errs` |

数据接口（方便别的程序用）：`GET /state`（整包 JSON）、`GET /health`、`POST /push`。
页面每秒轮询 `/state`，没有 WebSocket/第三方依赖。

## 4. 开机自启（板子上，不需要 sudo）

`~/.config/systemd/user/a3d-web.service`：

```ini
[Unit]
Description=A3D GNSS/Chassis -> PC Web UI
After=network-online.target

[Service]
Type=simple
WorkingDirectory=/home/cat/work_space_A3DE
# 三选一，按你的场景改
ExecStart=/usr/bin/python3 /home/cat/work_space_A3DE/board_web_client.py --mode ssh --ssh-host 192.168.1.50 --ssh-user cat
# ExecStart=/usr/bin/python3 /home/cat/work_space_A3DE/board_web_client.py --mode local
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
```

```bash
systemctl --user daemon-reload
systemctl --user enable --now a3d-web.service
loginctl enable-linger cat          # 不开 SSH 登录也在开机后启动
systemctl --user status a3d-web     # 看状态
journalctl --user -u a3d-web -f     # 看日志
```

## 5. 排错

| 现象 | 处理 |
|---|---|
| `ssh 连接失败/远端未启动` | 先做一次 `ssh-copy-id`；确认电脑开着 sshd（`sudo systemctl enable --now ssh`）；`--dry-run` 看命令 |
| 电脑网页一直 `--` | 板子日志里看有没有 `[transport] 电脑端已监听`；`curl http://127.0.0.1:8099/health` 看包数是否增长 |
| GNSS 全 `--` | `python3 gnss_nmea.py --once` 单独验证；串口权限见 `fix_lower_uart.sh` |
| 底盘 `--` | `python3 slave_uart_test.py --scan` 确认 `/dev/ttyACM0` 会回 `STATUS` |
| 板子 IP 变了 | `--mode local` 时以启动日志打印的地址为准；SSH 模式建议在路由器给电脑/板子绑定静态 IP |
| 页面打开空白 | 直接 `curl -s http://<IP>:8099/ \| head`，若正常是浏览器缓存，强刷一次 |

## 6. 本机实测记录（2026-11-08）

| 链路 | 结果 |
|---|---|
| `--mode http` → 本地服务 | ✔ 7 包，含 GNSS(1 星/未定位)、底盘(yaw -15.8)、板子(44.4℃ / WiFi -41 dBm) |
| `--mode stdout` → `pc_web_ui --stdin`（等价 SSH 管道） | ✔ 纯 JSON 无杂质，服务端 `ACK n seq=n` 回传正常 |
| `--mode local` | ✔ http://192.168.1.105:18992/ 正常返回 |
| `--mode ssh --dry-run` | ✔ scp/ssh 命令构造正确（`mkdir -p "~/.a3d_web"` 双引号保留 ~ 展开） |
| 页面 HTML/JS | ✔ 23 个 DOM id 与 JS 引用完全一致，`node --check` 语法通过 |

> SSH 传输本身没在本机做真机联调（没有第二台电脑），但数据通路用的正是已验证的
> stdin 管道，`ssh`/`scp` 均为系统自带标准工具；`--dry-run` 已确认命令构造无误。
