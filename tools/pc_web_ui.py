#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""接收端 + Web UI：跑在**电脑**上（也可以跑在开发板上），浏览器打开即可看数据。

零依赖（Python 3 标准库），一个文件搞定：HTTP 服务 + 页面 + 数据接收。

三种收数据方式：
  1) SSH 管道模式（推荐，板子主动 ssh 过来）
       python3 pc_web_ui.py --stdin --port 8099
     ← 板子侧：python3 board_web_client.py --mode ssh --ssh-host <电脑IP>
  2) HTTP 推送模式
       python3 pc_web_ui.py --port 8099
     ← 板子侧：python3 board_web_client.py --mode http --url http://<电脑IP>:8099/push
  3) 手动灌数据（调试）
       echo '{"gnss":{"fix":1}}' | python3 pc_web_ui.py --stdin --port 8099

页面：http://<本机IP>:8099/     数据接口：/state  /push  /health
"""

from __future__ import annotations

import argparse
import collections
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# --------------------------------------------------------------------------- #
# 共享状态
# --------------------------------------------------------------------------- #
class Store:
    def __init__(self, history: int = 120):
        self.lock = threading.Lock()
        self.latest: dict | None = None
        self.history: collections.deque = collections.deque(maxlen=history)
        self.log: collections.deque = collections.deque(maxlen=80)
        self.received = 0
        self.last_rx = 0.0

    def update(self, packet: dict) -> None:
        with self.lock:
            self.latest = packet
            self.history.append(packet)
            self.received += 1
            self.last_rx = time.time()

    def note(self, text: str) -> None:
        with self.lock:
            self.log.append(f"{time.strftime('%H:%M:%S')} {text}")

    def snapshot(self) -> dict:
        with self.lock:
            age = (time.time() - self.last_rx) if self.last_rx else None
            return {
                "server_time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "packets": self.received,
                "age_s": round(age, 1) if age is not None else None,
                "latest": self.latest,
                "history": list(self.history),
                "log": list(self.log),
            }


STORE = Store()


# --------------------------------------------------------------------------- #
# 页面
# --------------------------------------------------------------------------- #
PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>A3D 上位机监视</title>
<style>
  :root{
    --bg:#0d1117; --card:#161b22; --line:#30363d; --fg:#e6edf3; --dim:#8b949e;
    --ok:#3fb950; --warn:#d29922; --bad:#f85149; --accent:#58a6ff;
  }
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 -apple-system,"Segoe UI",
       "Noto Sans CJK SC","Microsoft YaHei",sans-serif}
  header{display:flex;align-items:center;gap:12px;padding:14px 20px;border-bottom:1px solid var(--line)}
  header h1{font-size:16px;margin:0;font-weight:600}
  .dot{width:9px;height:9px;border-radius:50%;background:var(--bad);display:inline-block}
  .dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
  .meta{margin-left:auto;color:var(--dim);font-size:12px;display:flex;gap:16px}
  main{padding:16px 20px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr))}
  .card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px 16px}
  .card h2{margin:0 0 10px;font-size:13px;color:var(--dim);font-weight:600;letter-spacing:.4px}
  .row{display:flex;justify-content:space-between;gap:12px;padding:3px 0;font-variant-numeric:tabular-nums}
  .row span:first-child{color:var(--dim)}
  .big{font-size:22px;font-weight:600}
  .ok{color:var(--ok)} .warn{color:var(--warn)} .bad{color:var(--bad)} .accent{color:var(--accent)}
  .wide{grid-column:1/-1}
  #bars{display:flex;align-items:flex-end;gap:2px;height:56px}
  #bars i{flex:1;background:var(--accent);border-radius:1px 1px 0 0;min-height:1px;opacity:.85}
  #log{font:12px/1.6 ui-monospace,Consolas,monospace;color:var(--dim);max-height:150px;overflow:auto;
       white-space:pre-wrap;word-break:break-all}
  .err{color:var(--bad);font-size:12px}
  footer{padding:8px 20px 24px;color:var(--dim);font-size:12px}
</style>
</head>
<body>
<header>
  <h1>A3D 上位机监视</h1>
  <span class="dot" id="dot"></span><span id="conn" style="font-size:12px;color:#8b949e">连接中</span>
  <div class="meta">
    <span>包序号 <b id="seq">--</b></span>
    <span>更新 <b id="age">--</b></span>
    <span id="host">--</span>
  </div>
</header>
<main>
  <section class="card">
    <h2>GNSS 定位</h2>
    <div class="row"><span>状态</span><span class="big" id="fix">--</span></div>
    <div class="row"><span>卫星（可见/用于定位）</span><span id="sats">--</span></div>
    <div class="row"><span>纬度</span><span id="lat">--</span></div>
    <div class="row"><span>经度</span><span id="lon">--</span></div>
    <div class="row"><span>海拔 / HDOP</span><span id="alt">--</span></div>
    <div class="row"><span>速度 / 航向</span><span id="spd">--</span></div>
    <div class="row"><span>UTC / 天线</span><span id="utc">--</span></div>
  </section>

  <section class="card">
    <h2>下位机（STM32 底盘）</h2>
    <div class="row"><span>状态</span><span class="big" id="cstate">--</span></div>
    <div class="row"><span>yaw</span><span id="cyaw">--</span></div>
    <div class="row"><span>就绪 / yaw 有效</span><span id="cready">--</span></div>
    <div class="row"><span>原始回复</span><span id="craw" style="font-size:12px">--</span></div>
  </section>

  <section class="card">
    <h2>开发板</h2>
    <div class="row"><span>CPU 温度</span><span id="temp">--</span></div>
    <div class="row"><span>负载 (1/5/15m)</span><span id="load">--</span></div>
    <div class="row"><span>内存占用</span><span id="mem">--</span></div>
    <div class="row"><span>WiFi 信号</span><span id="rssi">--</span></div>
    <div class="row"><span>运行时长</span><span id="uptime">--</span></div>
  </section>

  <section class="card wide">
    <h2>可见卫星数（最近 60 包）</h2>
    <div id="bars"></div>
  </section>

  <section class="card wide">
    <h2>日志</h2>
    <div id="log">等待数据……</div>
  </section>
</main>
<footer>由开发板经 SSH 推送；页面每秒轮询 <code>/state</code>。数据源：ATGM336H-5N（NMEA）+ STM32 底盘（UART1 ASCII）。</footer>

<script>
const $ = id => document.getElementById(id);
const fmt = (v, n = 2) => (v === null || v === undefined || v === '') ? '--'
                   : (typeof v === 'number' ? v.toFixed(n) : v);

function render(d) {
  const p = d.latest || {};
  const g = p.gnss || {}, c = p.chassis || {}, s = p.sys || {};
  const fixq = String(g.fix_quality ?? '0');
  const fixed = !(fixq === '0' || g.fix_quality === null || g.fix_quality === undefined);

  $('fix').textContent = fixed ? ('✔ ' + (g.fix_text || '定位')) : ('✘ ' + (g.fix_text || '未定位'));
  $('fix').className = 'big ' + (fixed ? 'ok' : 'bad');
  $('sats').textContent = `${g.sats_view ?? '--'} / ${g.sats_used ?? '--'}`;
  $('lat').textContent = fmt(g.lat, 7);
  $('lon').textContent = fmt(g.lon, 7);
  $('alt').textContent = `${fmt(g.alt, 1)} m / ${fmt(g.hdop, 1)}`;
  $('spd').textContent = `${fmt(g.speed_mps, 2)} m/s / ${fmt(g.course, 1)}°`;
  $('utc').textContent = `${g.utc || '--'} / ${g.antenna || '--'}`;

  $('cstate').textContent = c.state === undefined || c.state === null ? '--' : `state=${c.state}`;
  $('cstate').className = 'big ' + (c.state ? 'accent' : '');
  $('cyaw').textContent = fmt(c.yaw, 1) + '°';
  $('cready').textContent = `${c.ready ?? '--'} / ${c.yawv ?? '--'}`;
  $('craw').textContent = c.raw || '--';

  $('temp').textContent = fmt(s.temp_c, 1) + ' °C';
  $('temp').className = s.temp_c > 80 ? 'bad' : (s.temp_c > 65 ? 'warn' : 'ok');
  $('load').textContent = (s.load || []).map(v => v.toFixed(2)).join(' / ') || '--';
  $('mem').textContent = fmt(s.mem_used_pct, 1) + ' %';
  $('rssi').textContent = s.wifi_rssi === null || s.wifi_rssi === undefined ? '--' : s.wifi_rssi + ' dBm';
  $('uptime').textContent = s.uptime_s ? (s.uptime_s / 3600).toFixed(1) + ' h' : '--';

  $('seq').textContent = p.seq ?? '--';
  $('host').textContent = p.host || '--';
  $('age').textContent = d.age_s === null || d.age_s === undefined ? '--' : d.age_s + ' s';

  const hist = d.history || [];
  const maxv = Math.max(4, ...hist.map(h => (h.gnss && h.gnss.sats_view) || 0));
  $('bars').innerHTML = hist.slice(-60).map(h => {
    const v = (h.gnss && h.gnss.sats_view) || 0;
    const hgt = Math.max(2, v / maxv * 54);
    const col = v >= 4 ? '#3fb950' : (v > 0 ? '#d29922' : '#30363d');
    return `<i style="height:${hgt}px;background:${col}" title="${v} 颗"></i>`;
  }).join('');

  const logs = (d.log || []).slice(-40).concat(
     (p.errs && p.errs.length) ? ['⚠ ' + p.errs.join('; ')] : []);
  $('log').textContent = logs.join('\\n') || '（无日志）';
  $('log').className = (p.errs && p.errs.length) ? 'err' : '';

  $('dot').className = 'dot on';
  $('conn').textContent = '已连接';
}

async function tick() {
  try {
    const r = await fetch('/state?t=' + Date.now(), {cache: 'no-store'});
    render(await r.json());
  } catch (e) {
    $('dot').className = 'dot';
    $('conn').textContent = '断开';
  }
}
tick();
setInterval(tick, 1000);
</script>
</body>
</html>
"""


# --------------------------------------------------------------------------- #
# HTTP 服务
# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    server_version = "A3DWebUI/1.0"

    def log_message(self, fmt: str, *args) -> None:  # 别把每个请求都刷到终端
        pass

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self._send(200, PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/state":
            body = json.dumps(STORE.snapshot(), ensure_ascii=False).encode("utf-8")
            self._send(200, body, "application/json; charset=utf-8")
        elif path == "/health":
            snap = STORE.snapshot()
            body = json.dumps({"ok": True, "packets": snap["packets"],
                               "age_s": snap["age_s"]}).encode()
            self._send(200, body, "application/json")
        else:
            self._send(404, b'{"error":"not found"}', "application/json")

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?")[0]
        if path != "/push":
            self._send(404, b'{"error":"not found"}', "application/json")
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length)
            packet = json.loads(raw.decode("utf-8"))
            if not isinstance(packet, dict):
                raise ValueError("packet 必须是 JSON 对象")
        except Exception as exc:  # noqa: BLE001
            STORE.note(f"POST /push 解析失败: {exc}")
            self._send(400, json.dumps({"error": str(exc)}).encode(), "application/json")
            return
        STORE.update(packet)
        STORE.note(f"收到第 {STORE.received} 包（HTTP），{len(raw)} 字节")
        self._send(200, b'{"ok":true}', "application/json")


def stdin_reader(store: Store) -> None:
    """从 stdin 读 JSON 行（SSH 管道模式）。"""
    print("READY 等待 stdin 数据……", flush=True)
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            packet = json.loads(line)
        except json.JSONDecodeError as exc:
            store.note(f"stdin 解析失败: {exc}")
            continue
        if isinstance(packet, dict):
            store.update(packet)
            # 往回打一行确认，板子侧能看到吞吐是否正常
            print(f"ACK {store.received} seq={packet.get('seq')}", flush=True)
    store.note("stdin 关闭（板子断开）")
    print("EOF stdin 关闭", flush=True)


def serve(port: int, bind: str) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((bind, port), Handler)
    httpd.daemon_threads = True
    return httpd


def main() -> int:
    parser = argparse.ArgumentParser(
        description="A3D 上位机监视 Web UI（零依赖）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--port", type=int, default=8099, help="HTTP 端口，默认 8099")
    parser.add_argument("--bind", default="0.0.0.0", help="监听地址，默认 0.0.0.0")
    parser.add_argument("--stdin", action="store_true", help="从 stdin 读 JSON 行（SSH 管道模式）")
    parser.add_argument("--quiet", action="store_true", help="少打印")
    args = parser.parse_args()

    httpd = serve(args.port, args.bind)
    if args.stdin:
        threading.Thread(target=stdin_reader, args=(STORE,), daemon=True).start()
    print(f"LISTENING {args.port}", flush=True)
    print(f"打开浏览器： http://127.0.0.1:{args.port}/", flush=True)
    if not args.quiet:
        STORE.note("Web UI 启动")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出", flush=True)
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
