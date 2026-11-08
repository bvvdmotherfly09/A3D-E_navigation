#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最简本地 Web UI：板子自己读串口，浏览器打开就能看。单文件、零依赖。

    python3 web_ui.py                 # 然后浏览器开 http://<板子IP>:8080/
    python3 web_ui.py --port 9000
    python3 web_ui.py --no-gnss       # 只看底盘
    python3 web_ui.py --no-chassis    # 只看 GNSS

页面每秒刷新一次。串口拔了/没插不影响页面，会显示"未连接"并每 5 秒自动重试。
注意：同一个串口同时只能被一个进程打开，别和别的脚本抢。
"""

from __future__ import annotations

import argparse
import json
import os
import select
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SPEED = {4800: termios.B4800, 9600: termios.B9600, 19200: termios.B19200,
         38400: termios.B38400, 57600: termios.B57600, 115200: termios.B115200}

STATE: dict = {"gnss": None, "chassis": None, "errs": [], "time": "--"}
LOCK = threading.Lock()


# --------------------------------------------------------------------------- #
# 串口
# --------------------------------------------------------------------------- #
class Port:
    """8N1 raw 串口，按行读。"""

    def __init__(self, path: str, baud: int):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attr = termios.tcgetattr(self.fd)
        iflag, oflag, cflag, lflag, _i, _o, cc = attr
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                   | termios.INLCR | termios.IGNCR | termios.ICRNL
                   | termios.IXON | termios.IXOFF)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                   | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        sp = SPEED[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, sp, sp, cc])
        self.buf = b""

    def lines(self, timeout: float = 0.5) -> list[str]:
        out, end = [], time.monotonic() + timeout
        while True:
            left = max(0.0, end - time.monotonic())
            if not select.select([self.fd], [], [], left)[0]:
                break
            try:
                chunk = os.read(self.fd, 4096)
            except (BlockingIOError, OSError):
                break
            if not chunk:
                break
            self.buf += chunk
            while b"\n" in self.buf:
                raw, _, self.buf = self.buf.partition(b"\n")
                text = raw.decode("ascii", "ignore").strip()
                if text:
                    out.append(text)
        return out

    def write(self, text: str) -> None:
        os.write(self.fd, (text + "\n").encode())

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


# --------------------------------------------------------------------------- #
# 解析
# --------------------------------------------------------------------------- #
def dm2deg(value: str, hemi: str):
    """ddmm.mmmm -> 十进制度"""
    dot = value.find(".")
    if dot < 3:
        return None
    try:
        deg = float(value[: dot - 2]) + float(value[dot - 2:]) / 60.0
    except ValueError:
        return None
    return round(-deg if hemi in ("S", "W") else deg, 7)


class Gnss:
    FIX = {"0": "未定位", "1": "单点定位", "2": "差分定位", "3": "PPS",
           "4": "RTK 固定", "5": "RTK 浮点", "6": "航位推算"}

    def __init__(self):
        self.d: dict = {"fix": "未定位", "sats": 0, "used": 0, "lat": None,
                        "lon": None, "alt": None, "speed": None,
                        "course": None, "hdop": None, "utc": "--",
                        "antenna": "--"}
        self._view: dict[str, int] = {}   # 本轮各星座可见卫星数

    def feed(self, line: str) -> None:
        if not line.startswith("$"):
            return
        p = line[1:].split("*")[0].split(",")
        t = p[0]
        try:
            if t.endswith("GGA") and len(p) > 9:
                self.d["fix"] = self.FIX.get(p[6], "未知")
                self.d["used"] = int(p[7]) if p[7].isdigit() else 0
                self.d["hdop"] = float(p[8]) if p[8] else None
                self.d["alt"] = float(p[9]) if p[9] else None
                self.d["lat"] = dm2deg(p[2], p[3]) if p[2] else None
                self.d["lon"] = dm2deg(p[4], p[5]) if p[4] else None
                self.d["utc"] = (f"{p[1][:2]}:{p[1][2:4]}:{p[1][4:6]}"
                                 if len(p[1]) >= 6 else "--")
            elif t.endswith("GSV") and len(p) > 3:
                self._view[t[:2]] = int(p[3]) if p[3].isdigit() else 0
                self.d["sats"] = sum(self._view.values())
            elif t.endswith("RMC") and len(p) > 8:
                knots = float(p[7]) if p[7] else None
                if knots is not None and p[2] != "V":
                    self.d["speed"] = round(knots * 0.514444, 2)
                self.d["course"] = float(p[8]) if p[8] else None
            elif t.endswith("TXT") and len(p) > 4:
                self.d["antenna"] = p[4] or "--"
        except (ValueError, IndexError):
            pass

    def reset_cycle(self) -> None:
        """每轮先把本轮要重算的字段清掉，避免数据过期。"""
        self._view.clear()
        self.d["sats"] = 0


def parse_status(line: str) -> dict:
    """STATUS state=0 yaw=-9.6 ready=1 yawv=1 age=0 dirv=0 -> dict"""
    out = {"raw": line}
    for tok in line.split()[1:]:
        k, _, v = tok.partition("=")
        if k:
            try:
                out[k] = float(v) if "." in v else int(v)
            except ValueError:
                out[k] = v
    return out


# --------------------------------------------------------------------------- #
# 采集线程
# --------------------------------------------------------------------------- #
def collector(gnss_port, gnss_baud, chassis_port, chassis_baud,
              use_gnss: bool, use_chassis: bool) -> None:
    gnss = Gnss()
    g_link = c_link = None
    g_err = c_err = ""
    retry = 0.0

    while True:
        errs = []
        now = time.monotonic()

        # --- GNSS ---
        if use_gnss:
            if g_link is None and now >= retry:
                try:
                    g_link, g_err = Port(gnss_port, gnss_baud), ""
                    print(f"[gnss] 打开 {gnss_port} @ {gnss_baud}", flush=True)
                except OSError as exc:
                    g_err = f"{gnss_port}: {exc.strerror or exc}"
            if g_link is not None:
                try:
                    gnss.reset_cycle()
                    for line in g_link.lines(0.6):
                        gnss.feed(line)
                except OSError as exc:
                    g_err = str(exc)
                    g_link.close()
                    g_link = None
            if g_link is None:
                errs.append(f"GNSS 未连接（{g_err}）")

        # --- 底盘 ---
        chassis = None
        if use_chassis:
            if c_link is None and now >= retry:
                try:
                    c_link, c_err = Port(chassis_port, chassis_baud), ""
                    print(f"[chassis] 打开 {chassis_port} @ {chassis_baud}", flush=True)
                except OSError as exc:
                    c_err = f"{chassis_port}: {exc.strerror or exc}"
            if c_link is not None:
                try:
                    c_link.write("?")
                    for line in c_link.lines(0.4):
                        if line.startswith("STATUS"):
                            chassis = parse_status(line)
                            break
                    if chassis is None:
                        errs.append("底盘：'?' 无回复")
                except OSError as exc:
                    c_err = str(exc)
                    c_link.close()
                    c_link = None
            if c_link is None:
                errs.append(f"底盘未连接（{c_err}）")

        if g_link is None or (use_chassis and c_link is None):
            retry = time.monotonic() + 5.0
        else:
            retry = 0.0

        with LOCK:
            STATE["gnss"] = gnss.d if use_gnss else None
            STATE["chassis"] = chassis
            STATE["errs"] = errs
            STATE["time"] = time.strftime("%H:%M:%S")
        time.sleep(0.2)


# --------------------------------------------------------------------------- #
# 页面
# --------------------------------------------------------------------------- #
PAGE = """<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A3D 状态</title><style>
body{margin:0;background:#0f1216;color:#e6edf3;font:15px/1.6 -apple-system,"Noto Sans CJK SC",sans-serif}
.wrap{max-width:760px;margin:0 auto;padding:20px}
h1{font-size:17px;margin:0 0 4px}
.sub{color:#8b949e;font-size:12px;margin-bottom:16px}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:12px 16px;margin-bottom:12px}
.box h2{font-size:12px;color:#8b949e;margin:0 0 8px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:3px 0;font-variant-numeric:tabular-nums}
.r span:first-child{color:#8b949e}
.ok{color:#3fb950}.bad{color:#f85149}.big{font-size:19px;font-weight:600}
.err{color:#f85149;font-size:13px}
</style></head><body><div class="wrap">
<h1>A3D 状态</h1><div class="sub">每 1 秒刷新 · 更新于 <b id="t">--</b></div>

<div class="box"><h2>GNSS</h2>
  <div class="r"><span>定位</span><span class="big" id="fix">--</span></div>
  <div class="r"><span>卫星（可见 / 用于定位）</span><span id="sats">--</span></div>
  <div class="r"><span>纬度</span><span id="lat">--</span></div>
  <div class="r"><span>经度</span><span id="lon">--</span></div>
  <div class="r"><span>海拔 / HDOP</span><span id="alt">--</span></div>
  <div class="r"><span>速度 / 航向</span><span id="spd">--</span></div>
  <div class="r"><span>UTC / 天线</span><span id="utc">--</span></div>
</div>

<div class="box"><h2>下位机底盘</h2>
  <div class="r"><span>state</span><span class="big" id="cs">--</span></div>
  <div class="r"><span>yaw</span><span id="cyaw">--</span></div>
  <div class="r"><span>ready / yawv</span><span id="cr">--</span></div>
</div>

<div class="err" id="err"></div>
</div>
<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);
async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const g=d.gnss||{}, c=d.chassis||{};
    $('t').textContent=d.time;
    $('fix').textContent=g.fix||'--';
    $('fix').className='big '+((g.fix&&g.fix!=='未定位'&&g.fix!=='--')?'ok':'bad');
    $('sats').textContent=(g.sats??'--')+' / '+(g.used??'--');
    $('lat').textContent=n(g.lat,7);
    $('lon').textContent=n(g.lon,7);
    $('alt').textContent=n(g.alt,1)+' m / '+n(g.hdop,1);
    $('spd').textContent=n(g.speed,2)+' m/s / '+n(g.course,1)+'°';
    $('utc').textContent=(g.utc||'--')+' / '+(g.antenna||'--');
    $('cs').textContent=c.state===undefined?'--':'state='+c.state;
    $('cyaw').textContent=n(c.yaw,1)+'°';
    $('cr').textContent=(c.ready??'--')+' / '+(c.yawv??'--');
    $('err').textContent=(d.errs||[]).join(' · ');
  }catch(e){ $('err').textContent='页面与板子断开：'+e; }
}
tick(); setInterval(tick,1000);
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/":
            body = PAGE.encode()
            ctype = "text/html; charset=utf-8"
        elif path == "/data":
            with LOCK:
                body = json.dumps(STATE, ensure_ascii=False).encode()
            ctype = "application/json; charset=utf-8"
        else:
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass


# --------------------------------------------------------------------------- #
def main() -> int:
    ap = argparse.ArgumentParser(description="最简本地 Web UI（板子自己起页面）")
    ap.add_argument("-p", "--port", type=int, default=8080)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--gnss-port", default="/dev/ttyUSB0")
    ap.add_argument("--gnss-baud", type=int, default=9600)
    ap.add_argument("--chassis-port", default="/dev/ttyACM0")
    ap.add_argument("--chassis-baud", type=int, default=115200)
    ap.add_argument("--no-gnss", action="store_true")
    ap.add_argument("--no-chassis", action="store_true")
    a = ap.parse_args()

    threading.Thread(target=collector, daemon=True, args=(
        a.gnss_port, a.gnss_baud, a.chassis_port, a.chassis_baud,
        not a.no_gnss, not a.no_chassis)).start()

    httpd = ThreadingHTTPServer((a.bind, a.port), Handler)
    httpd.daemon_threads = True
    ip = "127.0.0.1"
    try:
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
    except OSError:
        pass
    print(f"打开浏览器： http://{ip}:{a.port}/   （Ctrl-C 退出）", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
