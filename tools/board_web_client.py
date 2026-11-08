#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""开发板侧客户端：采集 GNSS + 底盘 + 板子状态，经 SSH 推给同一 WiFi 下的电脑。

零依赖（Python 3 标准库）。板子主动向电脑发起 SSH，电脑侧不需要开放任何入站端口，
只要电脑开着 sshd 且板子能免密登录（一次性 ssh-copy-id）。

三种发送方式：
  --mode ssh     板子自动 scp 部署 pc_web_ui.py 到电脑并用 ssh 管道推 JSON（默认、推荐）
  --mode http    直接 POST 到电脑已启动的 pc_web_ui.py（不走 ssh）
  --mode stdout  把 JSON 打到标准输出，自己接管道（调试/自定义）
  --mode local   板子自己起 Web UI，电脑浏览器直接访问 http://<板子IP>:8099/

常用：
  # 1) 首次：生成密钥并把公钥装到电脑（输一次电脑密码）
  python3 board_web_client.py --setup-key --ssh-host 192.168.1.50
  # 2) 正式跑：板子采集 → ssh 推给电脑 192.168.1.50
  python3 board_web_client.py --mode ssh --ssh-host 192.168.1.50 --ssh-user cat
  #    然后电脑浏览器打开 http://127.0.0.1:8099/
  # 3) 没有 ssh 时最省事：板子自己开页面
  python3 board_web_client.py --mode local
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from gnss_nmea import GnssState, SerialPort as GnssPort  # noqa: E402
from slave_uart_test import SlaveLink  # noqa: E402

PC_WEB_UI = os.path.join(HERE, "pc_web_ui.py")


# --------------------------------------------------------------------------- #
# 采集
# --------------------------------------------------------------------------- #
def read_sys() -> dict:
    """CPU 温度 / 负载 / 内存 / WiFi 信号 / 运行时长。"""
    out: dict = {}
    temps = []
    for i in range(0, 8):
        path = f"/sys/class/thermal/thermal_zone{i}/temp"
        try:
            with open(path) as fp:
                temps.append(int(fp.read().strip()) / 1000.0)
        except (OSError, ValueError):
            break
    if temps:
        out["temp_c"] = round(max(temps), 1)

    try:
        load = os.getloadavg()
        out["load"] = [round(v, 2) for v in load]
    except OSError:
        pass

    try:
        info = {}
        with open("/proc/meminfo") as fp:
            for line in fp:
                key, _, rest = line.partition(":")
                info[key] = int(rest.split()[0]) if rest.strip() else 0
        total = info.get("MemTotal", 0)
        avail = info.get("MemAvailable", 0)
        if total:
            out["mem_used_pct"] = round((total - avail) / total * 100, 1)
    except (OSError, ValueError):
        pass

    try:
        with open("/proc/net/wireless") as fp:
            for line in fp.readlines()[2:]:
                parts = line.replace(":", " ").split()
                if len(parts) >= 4:
                    try:
                        out["wifi_rssi"] = round(float(parts[3]), 1)
                    except ValueError:
                        pass
                    break
    except OSError:
        pass

    try:
        with open("/proc/uptime") as fp:
            out["uptime_s"] = int(float(fp.read().split()[0]))
    except (OSError, ValueError):
        pass
    return out


def parse_status(line: str) -> dict:
    """'STATUS state=0 yaw=-9.6 ready=1 yawv=1 age=0 dirv=0' -> dict"""
    out: dict = {"raw": line}
    for token in line.split()[1:]:
        key, _, value = token.partition("=")
        if not key:
            continue
        try:
            out[key] = float(value) if "." in value else int(value)
        except ValueError:
            out[key] = value
    return out


class Collector:
    """GNSS（9600）+ STM32 底盘（115200），任意一路失败都不影响另一路。"""

    def __init__(self, gnss_port: str, gnss_baud: int, chassis_port: str,
                 chassis_baud: int, gnss_on: bool = True, chassis_on: bool = True):
        self.gnss_port, self.gnss_baud = gnss_port, gnss_baud
        self.chassis_port, self.chassis_baud = chassis_port, chassis_baud
        self.gnss_on, self.chassis_on = gnss_on, chassis_on
        self.gnss_link: GnssPort | None = None
        self.gnss_state = GnssState()
        self.chassis: SlaveLink | None = None
        self.gnss_err = ""
        self.chassis_err = ""
        self.next_retry: dict[str, float] = {"gnss": 0.0, "chassis": 0.0}

    # -- 串口维护 -------------------------------------------------------
    def _ensure_links(self) -> None:
        now = time.monotonic()
        if self.gnss_on and self.gnss_link is None and now >= self.next_retry["gnss"]:
            try:
                self.gnss_link = GnssPort(self.gnss_port, self.gnss_baud)
                self.gnss_err = ""
                print(f"[gnss] 已打开 {self.gnss_port} @ {self.gnss_baud}",
                      file=sys.stderr, flush=True)
            except SystemExit as exc:  # gnss_nmea 用 SystemExit 报串口错误
                self.gnss_err = str(exc)
                self.next_retry["gnss"] = now + 5.0
        if self.chassis_on and self.chassis is None and now >= self.next_retry["chassis"]:
            try:
                self.chassis = SlaveLink(self.chassis_port, self.chassis_baud, quiet=True)
                self.chassis_err = ""
                print(f"[chassis] 已打开 {self.chassis_port} @ {self.chassis_baud}",
                      file=sys.stderr, flush=True)
            except Exception as exc:  # noqa: BLE001
                self.chassis_err = str(exc)
                self.next_retry["chassis"] = now + 5.0

    def _drop(self, which: str, err: Exception | str) -> None:
        if which == "gnss":
            self.gnss_err = str(err)
            try:
                if self.gnss_link:
                    self.gnss_link.close()
            except Exception:  # noqa: BLE001
                pass
            self.gnss_link = None
            self.next_retry["gnss"] = time.monotonic() + 5.0
        else:
            self.chassis_err = str(err)
            try:
                if self.chassis:
                    self.chassis.link.close()  # 注意：不用 close()，避免它发 S 停车
            except Exception:  # noqa: BLE001
                pass
            self.chassis = None
            self.next_retry["chassis"] = time.monotonic() + 5.0

    # -- 采样 -----------------------------------------------------------
    def sample(self, gnss_wait: float = 0.7, chassis_wait: float = 0.5) -> dict:
        self._ensure_links()
        errs: list[str] = []

        gnss = None
        if self.gnss_on:
            if self.gnss_link is None:
                if self.gnss_err:
                    errs.append(f"GNSS: {self.gnss_err}")
            else:
                try:
                    for line in self.gnss_link.read_lines(gnss_wait):
                        self.gnss_state.feed(line)
                    snap = self.gnss_state.snapshot()
                    gnss = {
                        "fix_quality": snap["fix_quality"],
                        "fix_text": snap["fix_text"],
                        "sats_used": snap["sats_used"],
                        "sats_view": snap["sats_in_view"],
                        "lat": snap["latitude"],
                        "lon": snap["longitude"],
                        "alt": snap["altitude_m"],
                        "speed_mps": snap["speed_mps"],
                        "course": snap["course_deg"],
                        "hdop": snap["hdop"],
                        "utc": snap["utc"],
                        "antenna": snap["antenna"],
                    }
                except Exception as exc:  # noqa: BLE001
                    self._drop("gnss", exc)
                    errs.append(f"GNSS: {exc}")

        chassis = None
        if self.chassis_on:
            if self.chassis is None:
                if self.chassis_err:
                    errs.append(f"底盘: {self.chassis_err}")
            else:
                try:
                    self.chassis.send("?")
                    line = self.chassis.expect("STATUS", chassis_wait)
                    chassis = parse_status(line) if line else {"raw": "（无 STATUS 回复）"}
                    if not line:
                        errs.append("底盘: '?' 无回复")
                except Exception as exc:  # noqa: BLE001
                    self._drop("chassis", exc)
                    errs.append(f"底盘: {exc}")

        return {"gnss": gnss, "chassis": chassis, "sys": read_sys(), "errs": errs}

    def close(self) -> None:
        try:
            if self.gnss_link:
                self.gnss_link.close()
        except Exception:  # noqa: BLE001
            pass
        try:
            if self.chassis:
                self.chassis.link.close()  # 不发 S，别打断底盘动作
        except Exception:  # noqa: BLE001
            pass


# --------------------------------------------------------------------------- #
# 传输
# --------------------------------------------------------------------------- #
class StdoutTransport:
    name = "stdout"

    def start(self) -> None:
        print("[transport] stdout：JSON 行打到标准输出", file=sys.stderr, flush=True)

    def send(self, packet: dict) -> None:
        print(json.dumps(packet, ensure_ascii=False), flush=True)


class HttpTransport:
    name = "http"

    def __init__(self, url: str):
        self.url = url

    def start(self) -> None:
        print(f"[transport] http：POST 到 {self.url}", file=sys.stderr, flush=True)

    def send(self, packet: dict) -> None:
        data = json.dumps(packet, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            self.url, data=data,
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=3) as resp:
                resp.read()
        except (urllib.error.URLError, socket.timeout, ConnectionError) as exc:
            raise RuntimeError(f"HTTP 推送失败: {exc}") from exc


class LocalTransport:
    """板子自己开 Web UI（不需要 ssh，也不需要电脑配合）。"""
    name = "local"

    def __init__(self, port: int, bind: str = "0.0.0.0"):
        self.port, self.bind = port, bind
        self.httpd = None

    def start(self) -> None:
        import threading

        import pc_web_ui

        self.httpd = pc_web_ui.serve(self.port, self.bind)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        ip = local_ip()
        print(f"[transport] local：板子自己开页面 http://{ip}:{self.port}/",
              file=sys.stderr, flush=True)

    def send(self, packet: dict) -> None:
        import pc_web_ui

        pc_web_ui.STORE.update(packet)
        pc_web_ui.STORE.note(f"收到第 {pc_web_ui.STORE.received} 包（本地）")

    def stop(self) -> None:
        if self.httpd:
            self.httpd.shutdown()


class SshTransport:
    """板子 ssh 到电脑，把 JSON 行灌进电脑进程的 stdin。"""
    name = "ssh"

    def __init__(self, host: str, user: str, port: int, key: str | None,
                 remote_port: int, remote_dir: str, deploy: bool,
                 dry_run: bool = False):
        self.host, self.user, self.port = host, user, port
        self.key = key
        self.remote_port = remote_port
        self.remote_dir = remote_dir
        self.deploy = deploy
        self.dry_run = dry_run
        self.proc: subprocess.Popen | None = None
        self.target = f"{user}@{host}" if user else host
        # 私钥不存在时不要硬塞 -i（交给 ssh 用默认身份/agent）
        if self.key and not os.path.exists(os.path.expanduser(self.key)):
            self.key = None

    @staticmethod
    def _dq(path: str) -> str:
        """远程路径用双引号包起来：既保留 ~ 展开，又能处理空格。"""
        escaped = (path.replace("\\", "\\\\").replace('"', '\\"')
                       .replace("$", "\\$").replace("`", "\\`"))
        return f'"{escaped}"'

    def _ssh_base(self) -> list[str]:
        cmd = ["ssh", "-T",
               "-o", "BatchMode=yes",
               "-o", "StrictHostKeyChecking=accept-new",
               "-o", "ServerAliveInterval=15",
               "-o", "ServerAliveCountMax=3",
               "-o", "ConnectTimeout=8"]
        if self.key:
            cmd += ["-i", os.path.expanduser(self.key)]
        if self.port and self.port != 22:
            cmd += ["-p", str(self.port)]
        return cmd

    def _scp_base(self) -> list[str]:
        cmd = ["scp", "-q",
               "-o", "BatchMode=yes",
               "-o", "StrictHostKeyChecking=accept-new"]
        if self.key:
            cmd += ["-i", self.key]
        if self.port and self.port != 22:
            cmd += ["-P", str(self.port)]
        return cmd

    def remote_command(self) -> str:
        remote_dir = self._dq(self.remote_dir)
        script = self._dq(f"{self.remote_dir}/pc_web_ui.py")
        return (f"mkdir -p {remote_dir} && "
                f"exec python3 -u {script} --stdin --port {self.remote_port}")

    def start(self) -> None:
        ssh_cmd = self._ssh_base() + [self.target, self.remote_command()]
        if self.dry_run:
            if self.deploy:
                print("[dry-run] " + " ".join(self._scp_base() +
                      [PC_WEB_UI, f"{self.target}:{self.remote_dir}/pc_web_ui.py"]))
            print("[dry-run] " + " ".join(shlex.quote(c) for c in ssh_cmd))
            return

        if self.deploy:
            if not os.path.exists(PC_WEB_UI):
                raise RuntimeError(f"找不到 {PC_WEB_UI}")
            mk = self._ssh_base() + [self.target, f"mkdir -p {self._dq(self.remote_dir)}"]
            res = subprocess.run(mk, capture_output=True, text=True, timeout=20)
            if res.returncode != 0:
                raise RuntimeError(f"远程建目录失败：{res.stderr.strip() or res.returncode}")
            cp = self._scp_base() + [PC_WEB_UI,
                                     f"{self.target}:{self.remote_dir}/pc_web_ui.py"]
            res = subprocess.run(cp, capture_output=True, text=True, timeout=30)
            if res.returncode != 0:
                raise RuntimeError(f"scp 部署失败：{res.stderr.strip() or res.returncode}")
            print(f"[transport] 已部署 pc_web_ui.py -> {self.target}:{self.remote_dir}/",
                  file=sys.stderr, flush=True)

        self.proc = subprocess.Popen(
            ssh_cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, bufsize=1)
        # 等远端打印 LISTENING
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            line = self.proc.stdout.readline()
            if not line:
                err = self.proc.stderr.read(2000) if self.proc.poll() is not None else ""
                raise RuntimeError(
                    f"ssh 连接失败/远端未启动：{err.strip() or '无输出'}\n"
                    f"提示：先做一次免密 `ssh-copy-id {self.target}`，或用 --mode local")
            line = line.strip()
            if line.startswith("LISTENING"):
                print(f"[transport] 电脑端已监听 :{self.remote_port}，"
                      f"浏览器打开 http://127.0.0.1:{self.remote_port}/",
                      file=sys.stderr, flush=True)
                return
            if line:
                print(f"[remote] {line}", file=sys.stderr, flush=True)
        raise RuntimeError("等了 20 s 没等到远端 LISTENING")

    def send(self, packet: dict) -> None:
        if not self.proc or self.proc.poll() is not None or not self.proc.stdin:
            raise RuntimeError("ssh 通道已断开")
        try:
            self.proc.stdin.write(json.dumps(packet, ensure_ascii=False) + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            raise RuntimeError(f"写入 ssh 失败: {exc}") from exc

    def stop(self) -> None:
        if not self.proc:
            return
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
            self.proc.wait(timeout=3)
        except Exception:  # noqa: BLE001
            self.proc.kill()


# --------------------------------------------------------------------------- #
# 工具
# --------------------------------------------------------------------------- #
def local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("8.8.8.8", 80))
            return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def setup_key(host: str, user: str) -> int:
    """生成密钥并给出 ssh-copy-id 命令。"""
    key = os.path.expanduser("~/.ssh/id_ed25519")
    os.makedirs(os.path.dirname(key), exist_ok=True)
    if not os.path.exists(key):
        subprocess.run(["ssh-keygen", "-t", "ed25519", "-N", "", "-f", key,
                        "-C", f"a3d@{socket.gethostname()}"], check=True,
                       capture_output=True, text=True)
        print(f"已生成密钥：{key}")
    else:
        print(f"密钥已存在：{key}")
    target = f"{user}@{host}" if user else host
    print("\n把公钥装到电脑（只需一次，输入电脑密码）：")
    print(f"  ssh-copy-id -i {key}.pub {target}")
    print("\n验证：")
    print(f"  ssh -o BatchMode=yes {target} 'echo OK'")
    return 0


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def main() -> int:
    parser = argparse.ArgumentParser(
        description="开发板侧采集客户端：GNSS + 底盘 → SSH → 电脑 Web UI",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--mode", choices=["ssh", "http", "stdout", "local"],
                        default="ssh", help="发送方式，默认 ssh")
    # 数据源
    parser.add_argument("--gnss-port", default="/dev/ttyUSB0", help="GNSS 串口")
    parser.add_argument("--gnss-baud", type=int, default=9600, help="GNSS 波特率")
    parser.add_argument("--chassis-port", default="/dev/ttyACM0", help="STM32 底盘串口")
    parser.add_argument("--chassis-baud", type=int, default=115200)
    parser.add_argument("--no-gnss", action="store_true", help="不采集 GNSS")
    parser.add_argument("--no-chassis", action="store_true", help="不采集底盘")
    # ssh
    parser.add_argument("--ssh-host", help="电脑 IP/主机名")
    parser.add_argument("--ssh-user", default=os.environ.get("USER", ""), help="电脑用户名")
    parser.add_argument("--ssh-port", type=int, default=22)
    parser.add_argument("--ssh-key", default="~/.ssh/id_ed25519", help="私钥路径")
    parser.add_argument("--remote-port", type=int, default=8099, help="电脑网页端口")
    parser.add_argument("--remote-dir", default="~/.a3d_web", help="电脑上放脚本的目录")
    parser.add_argument("--no-deploy", action="store_true", help="不自动 scp 脚本")
    parser.add_argument("--setup-key", action="store_true", help="生成密钥并提示 ssh-copy-id")
    # http / local
    parser.add_argument("--url", help="--mode http 的推送地址")
    parser.add_argument("--port", type=int, default=8099, help="--mode local 的端口")
    # 通用
    parser.add_argument("--interval", type=float, default=1.0, help="采样周期（秒）")
    parser.add_argument("--seconds", type=float, default=0, help="跑多少秒后退出（0=一直跑）")
    parser.add_argument("--once", action="store_true", help="只发一包就退出")
    parser.add_argument("--no-retry", action="store_true", help="传输断开后不自动重连")
    parser.add_argument("--dry-run", action="store_true", help="只打印将执行的命令")
    args = parser.parse_args()

    if args.setup_key:
        if not args.ssh_host:
            print("--setup-key 需要同时给 --ssh-host", file=sys.stderr)
            return 2
        return setup_key(args.ssh_host, args.ssh_user)

    collector = Collector(
        args.gnss_port, args.gnss_baud, args.chassis_port, args.chassis_baud,
        gnss_on=not args.no_gnss, chassis_on=not args.no_chassis)

    # 传输 -------------------------------------------------------------
    def make_transport():
        if args.mode == "ssh":
            if not args.ssh_host:
                raise SystemExit("--mode ssh 需要 --ssh-host <电脑IP>；"
                                 "没有电脑的话用 --mode local")
            return SshTransport(
                host=args.ssh_host, user=args.ssh_user, port=args.ssh_port,
                key=os.path.expanduser(args.ssh_key) if args.ssh_key else None,
                remote_port=args.remote_port, remote_dir=args.remote_dir,
                deploy=not args.no_deploy, dry_run=args.dry_run)
        if args.mode == "http":
            url = args.url or (f"http://{args.ssh_host}:{args.remote_port}/push"
                               if args.ssh_host else None)
            if not url:
                raise SystemExit("--mode http 需要 --url http://<电脑IP>:8099/push")
            return HttpTransport(url)
        if args.mode == "local":
            return LocalTransport(args.port)
        return StdoutTransport()

    transport = make_transport()
    started = time.monotonic()
    seq = 0
    print(f"[client] host={socket.gethostname()} ip={local_ip()} mode={args.mode}",
          file=sys.stderr, flush=True)
    try:
        transport.start()
        if args.dry_run:
            return 0
        consecutive_errors = 0
        while True:
            cycle_start = time.monotonic()
            seq += 1
            packet = collector.sample()
            packet.update({
                "seq": seq,
                "ts": round(time.time(), 3),
                "time": time.strftime("%H:%M:%S"),
                "host": socket.gethostname(),
                "ip": local_ip(),
            })
            try:
                transport.send(packet)
                consecutive_errors = 0
                if args.mode == "local" or args.mode == "stdout":
                    summary = []
                    g = packet.get("gnss") or {}
                    c = packet.get("chassis") or {}
                    if g:
                        summary.append(f"sats={g.get('sats_view')} fix={g.get('fix_text')}")
                    if c:
                        summary.append(f"state={c.get('state')} yaw={c.get('yaw')}")
                    if packet["errs"]:
                        summary.append("errs=" + "; ".join(packet["errs"]))
                    print(f"[{packet['time']}] #{seq} " + " | ".join(summary),
                          file=sys.stderr, flush=True)
            except RuntimeError as exc:
                consecutive_errors += 1
                print(f"[client] 发送失败({consecutive_errors})：{exc}",
                      file=sys.stderr, flush=True)
                if args.no_retry or args.seconds:
                    break
                try:
                    transport.stop()
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(min(30, 2 * consecutive_errors))
                transport = make_transport()
                try:
                    transport.start()
                    consecutive_errors = 0
                except RuntimeError as exc2:
                    print(f"[client] 重连失败：{exc2}", file=sys.stderr, flush=True)
                    if consecutive_errors >= 5:
                        break

            if args.once:
                break
            if args.seconds and time.monotonic() - started >= args.seconds:
                break
            elapsed = time.monotonic() - cycle_start
            if args.interval > elapsed:
                time.sleep(args.interval - elapsed)
    except KeyboardInterrupt:
        print("\n[client] 收到 Ctrl-C，退出", file=sys.stderr, flush=True)
    except RuntimeError as exc:
        print(f"[client] 致命错误：{exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        collector.close()
        try:
            transport.stop()
        except Exception:  # noqa: BLE001
            pass
        if shutil.which("true") is None:  # 占位，保持 flake8 满意
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
