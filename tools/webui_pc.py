#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC 侧 Web UI：接收开发板推送的状态并显示，带**紧急停机**按钮。

场景：开发板用 WiFi 网卡开热点 → PC 连这个局域网 → 板子每秒把数据 POST 过来 →
电脑浏览器看状态；点「紧急停机」时 PC 把停止指令转发回板子，板子立刻给底盘发 S。

用法（在电脑上跑）：
    python3 webui_pc.py                 # 默认监听 0.0.0.0:8099
    python3 webui_pc.py --port 9000
    python3 webui_pc.py --board 10.42.0.1 --board-port 8080   # 板子地址固定时

板子侧对应命令（脚本启动时会打印出来，复制即可）：
    python3 web_ui.py --push-to http://<本机IP>:8099/push

零依赖，只用 Python 3 标准库。
"""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LOCK = threading.Lock()
BOARD_PORT = 8080
BOARD_FIXED = ""          # --board 指定的板子地址，空则自动从数据包学
STOP_WAIT_S = 3.0

STATE: dict = {
    "state": None,        # 板子上报的整包数据
    "board": "",          # 板子地址
    "rx": 0,              # 收到包数
    "last_rx": 0.0,
    "estop": None,        # 最近一次停机结果
}


# --------------------------------------------------------------------------- #
def snapshot() -> dict:
    with LOCK:
        age = (time.time() - STATE["last_rx"]) if STATE["last_rx"] else None
        return {
            "server_time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "state": STATE["state"],
            "board": STATE["board"],
            "rx": STATE["rx"],
            "age_s": round(age, 1) if age is not None else None,
            "online": age is not None and age < 5.0,
            "estop": STATE["estop"],
        }


def forward_stop() -> dict:
    """把 S 转发给板子的 POST /estop。"""
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    # 板子会在数据包里上报自己的 web 端口，优先用它
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没有收到过数据，不知道板子地址（可用 --board 指定）"}
    url = f"http://{board}:{web_port}/estop"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=STOP_WAIT_S) as resp:
            result = json.loads(resp.read().decode() or "{}")
        result["board"] = board
        print(f"[ESTOP] 转发到 {url} -> {result}", flush=True)
        return result
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        print(f"[ESTOP] 转发失败 {url}: {exc}", flush=True)
        return {"ok": False, "error": f"转发失败：{exc}", "board": board}


# --------------------------------------------------------------------------- #
PAGE = """<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A3D 监视 (PC)</title><style>
*{box-sizing:border-box}
body{margin:0;background:#0f1216;color:#e6edf3;font:15px/1.6 -apple-system,"Noto Sans CJK SC",sans-serif}
.wrap{max-width:820px;margin:0 auto;padding:20px}
h1{font-size:17px;margin:0}
.top{display:flex;align-items:center;gap:10px;margin-bottom:4px}
.dot{width:9px;height:9px;border-radius:50%;background:#f85149;display:inline-block}
.dot.on{background:#3fb950;box-shadow:0 0 8px #3fb950}
.sub{color:#8b949e;font-size:12px;margin:0 0 16px}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:12px 16px;margin-bottom:12px}
.box h2{font-size:12px;color:#8b949e;margin:0 0 8px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:3px 0;font-variant-numeric:tabular-nums}
.r span:first-child{color:#8b949e}
.ok{color:#3fb950}.bad{color:#f85149}.big{font-size:19px;font-weight:600}
#stop{width:100%;padding:22px;font-size:26px;font-weight:700;letter-spacing:6px;
  color:#fff;background:#c62828;border:none;border-radius:10px;cursor:pointer;
  box-shadow:0 4px 0 #7f1d1d;transition:.08s}
#stop:hover{background:#e53935}
#stop:active{transform:translateY(3px);box-shadow:0 1px 0 #7f1d1d}
#stop:disabled{background:#5a1f1f;color:#bbb;cursor:wait;box-shadow:none}
#stopmsg{margin-top:8px;font-size:13px;min-height:20px;color:#8b949e}
#stopmsg.ok{color:#3fb950}#stopmsg.bad{color:#f85149}
.warn{background:#2a1a1a;border:1px solid #7f1d1d;color:#ffb4ab;padding:10px 14px;
  border-radius:8px;margin-bottom:12px;font-size:13px;display:none}
</style></head><body><div class="wrap">
<div class="top"><h1>A3D 远程监视</h1><span class="dot" id="dot"></span>
  <span id="conn" class="sub" style="margin:0">连接中</span></div>
<p class="sub">板子 <b id="board">--</b> · 收包 <b id="rx">0</b> · 更新 <b id="upd">--</b></p>

<div class="box">
  <button id="stop">紧 急 停 机</button>
  <div id="stopmsg">点击立即向底盘发送停止指令（S）</div>
</div>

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

<div class="box"><h2>MID360s 雷达</h2>
  <div class="r"><span>状态</span><span class="big" id="lst">--</span></div>
  <div class="r"><span>点云频率 / 单帧大小</span><span id="lhz">--</span></div>
  <div class="r"><span>IMU 频率</span><span id="limu">--</span></div>
  <div class="r"><span>消息类型 / 累计帧</span><span id="lkind">--</span></div>
</div>

<div class="warn" id="warn"></div>
</div>
<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);
const kb=v=>v?(v/1024).toFixed(0)+' KB':'--';

async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const p=d.state||{}, g=p.gnss||{}, c=p.chassis||{}, l=p.lidar||{};
    const lr=l.lidar||{}, li=l.imu||{};
    $('dot').className='dot'+(d.online?' on':'');
    $('conn').textContent=d.online?'在线':'断开（等板子数据）';
    $('board').textContent=d.board||'--';
    $('rx').textContent=d.rx;
    $('upd').textContent=d.age_s===null?'--':d.age_s+' s 前';

    $('fix').textContent=g.fix||'--';
    $('fix').className='big '+((g.fix&&g.fix!=='未定位'&&g.fix!=='--')?'ok':'bad');
    $('sats').textContent=(g.sats??'--')+' / '+(g.used??'--');
    $('lat').textContent=n(g.lat,7); $('lon').textContent=n(g.lon,7);
    $('alt').textContent=n(g.alt,1)+' m / '+n(g.hdop,1);
    $('spd').textContent=n(g.speed,2)+' m/s / '+n(g.course,1)+'°';
    $('utc').textContent=(g.utc||'--')+' / '+(g.antenna||'--');

    $('cs').textContent=c.state===undefined?'--':'state='+c.state;
    $('cyaw').textContent=n(c.yaw,1)+'°';
    $('cr').textContent=(c.ready??'--')+' / '+(c.yawv??'--');

    const online=lr.age!==null&&lr.age!==undefined&&lr.age<2;
    $('lst').textContent=online?'在线':(l.status||'离线');
    $('lst').className='big '+(online?'ok':'bad');
    $('lhz').textContent=n(lr.hz,1)+' Hz / '+kb(lr.size);
    $('limu').textContent=n(li.hz,1)+' Hz';
    $('lkind').textContent=(lr.type||'--')+' / '+(lr.n??'--');

    const errs=(p.errs||[]).filter(Boolean);
    $('warn').style.display=errs.length?'block':'none';
    $('warn').textContent=errs.join(' · ');
    if(d.estop&&!$('stopmsg').dataset.done)
      $('stopmsg').textContent='最近一次停机：'+d.estop;
  }catch(e){ $('dot').className='dot'; $('conn').textContent='与本地服务断开'; }
}

$('stop').onclick=async()=>{
  const b=$('stop'), m=$('stopmsg');
  b.disabled=true; m.className=''; m.textContent='正在发送停止指令…';
  try{
    const r=await (await fetch('/estop',{method:'POST'})).json();
    const at=new Date().toLocaleTimeString();
    if(r.ok){
      m.className='ok';
      m.textContent='✔ 已发送（'+at+'）底盘回复：'+((r.reply&&r.reply.join(' '))||'无回显');
      m.dataset.done='1';
    }else{
      m.className='bad';
      m.textContent='✘ 停机失败（'+at+'）：'+(r.error||JSON.stringify(r));
    }
  }catch(e){ m.className='bad'; m.textContent='✘ 请求失败：'+e; }
  b.disabled=false;
};

tick(); setInterval(tick,1000);
</script></body></html>
"""


# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _reply(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/":
            self._reply(200, PAGE.encode(), "text/html; charset=utf-8")
        elif path == "/data":
            self._reply(200, json.dumps(snapshot(), ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        else:
            self._reply(404, b'{"error":"not found"}', "application/json")

    def do_POST(self):  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/push":
            try:
                length = int(self.headers.get("Content-Length") or 0)
                packet = json.loads(self.rfile.read(length).decode("utf-8"))
                if not isinstance(packet, dict):
                    raise ValueError("必须是 JSON 对象")
            except Exception as exc:  # noqa: BLE001
                self._reply(400, json.dumps({"error": str(exc)}).encode(),
                            "application/json")
                return
            with LOCK:
                STATE["state"] = packet
                STATE["rx"] += 1
                STATE["last_rx"] = time.time()
                STATE["board"] = packet.get("ip") or self.client_address[0]
            self._reply(200, b'{"ok":true}', "application/json")
        elif path == "/estop":
            result = forward_stop()
            with LOCK:
                STATE["estop"] = (time.strftime("%H:%M:%S") + " "
                                  + ("成功" if result.get("ok") else "失败"))
            self._reply(200, json.dumps(result, ensure_ascii=False).encode(),
                        "application/json")
        else:
            self._reply(404, b'{"error":"not found"}', "application/json")


# --------------------------------------------------------------------------- #
def local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sk:
            sk.connect(("8.8.8.8", 80))
            return sk.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def main() -> int:
    global BOARD_PORT, BOARD_FIXED
    ap = argparse.ArgumentParser(description="PC 侧 Web UI（含紧急停机）")
    ap.add_argument("-p", "--port", type=int, default=8099)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--board", default="", help="板子 IP（默认从收到的数据包自动学）")
    ap.add_argument("--board-port", type=int, default=8080, help="板子 web_ui.py 的端口")
    a = ap.parse_args()
    BOARD_PORT = a.board_port
    BOARD_FIXED = a.board

    httpd = ThreadingHTTPServer((a.bind, a.port), Handler)
    httpd.daemon_threads = True
    ip = local_ip()
    print(f"浏览器打开： http://{ip}:{a.port}/     （本机也可 http://127.0.0.1:{a.port}/）")
    print("在开发板上执行：")
    print(f"  python3 web_ui.py --push-to http://{ip}:{a.port}/push")
    print(f"（板子 IP 自动识别；紧急停机转发到 http://<板子>:{BOARD_PORT}/estop）",
          flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
