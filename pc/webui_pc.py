#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC 侧 Web UI：状态卡 + 紧急停机 + **3D 点云可视化**。

用法（在电脑上跑）：
    python3 webui_pc.py                      # 浏览器 http://127.0.0.1:8099/
    python3 webui_pc.py --cloud-topic /cloud_registered
    python3 webui_pc.py --no-cloud           # 关闭点云订阅（不装 ROS 也能用）

数据来源：
  1) 状态卡片 / 紧急停机：开发板 web_ui.py --push-to http://<本机IP>:8099/push
  2) 点云：订阅本机 ROS 2 话题（PC 自己跑 FAST-LIO 出来的 /cloud_registered，
     或 livox_bridge_rx.py 转发后由本机 FAST-LIO 产生的话题）

点云处理：每 N 帧取 1 帧 → 体素去重（默认 0.12 m）→ 限点数上限 → 网页 WebGL 渲染（无 CDN 依赖）。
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

import numpy as np

LOCK = threading.Lock()
BOARD_PORT = 8080
BOARD_FIXED = ""
STOP_WAIT_S = 3.0

STATE: dict = {
    "state": None, "board": "", "rx": 0, "last_rx": 0.0, "estop": None,
}
CLOUD: dict = {"xyz": None, "version": 0, "count": 0, "t": 0.0, "err": ""}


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


def cloud_info() -> dict:
    with LOCK:
        c = dict(CLOUD)
    return {"version": c["version"], "count": c["count"],
            "t": round(c["t"], 1) if c["t"] else 0, "err": c["err"]}


def forward_stop() -> dict:
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没收到数据，不知道板子地址（可用 --board 指定）"}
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
# 点云订阅（可选，需要 ROS 2）
# --------------------------------------------------------------------------- #
def cloud_watch(topic: str, voxel: float, rate_div: int, max_points: int) -> None:
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py import point_cloud2
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            CLOUD["err"] = f"ROS 不可用（{type(exc).__name__}）：先 source /opt/ros/.../setup.bash"
        return

    rclpy.init()
    node = rclpy.create_node("webui_pc_cloud")
    chunks: list[np.ndarray] = []
    counter = {"n": 0}

    def rebuild() -> None:
        if not chunks:
            return
        pts = np.concatenate(chunks, axis=0)
        chunks.clear()
        keys = np.floor(pts / voxel).astype(np.int64)     # 体素去重
        _, idx = np.unique(keys, axis=0, return_index=True)
        pts = pts[idx]
        if pts.shape[0] > max_points:                      # 超上限按平面距离裁剪
            d = np.linalg.norm(pts[:, :2], axis=1)
            keep = np.argpartition(d, max_points)[:max_points]
            pts = pts[keep]
        with LOCK:
            CLOUD["xyz"] = pts
            CLOUD["count"] = int(pts.shape[0])
            CLOUD["version"] += 1
            CLOUD["t"] = time.time()

    def on_cloud(msg) -> None:
        counter["n"] += 1
        if counter["n"] % max(1, rate_div):
            return
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True)
        except Exception:  # noqa: BLE001
            return
        if pts.size == 0:
            return
        chunks.append(np.asarray(pts, dtype=np.float32))
        if len(chunks) >= max(1, rate_div):
            rebuild()

    node.create_subscription(PointCloud2, topic, on_cloud, qos_profile_sensor_data)
    print(f"[cloud] 订阅 {topic}（voxel={voxel} m, 每 {rate_div} 帧取 1）", flush=True)
    try:
        rclpy.spin(node)
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            CLOUD["err"] = f"点云订阅异常：{exc}"
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


# --------------------------------------------------------------------------- #
PAGE = """<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A3D 监视 (PC)</title><style>
*{box-sizing:border-box}
body{margin:0;background:#0f1216;color:#e6edf3;font:14px/1.55 -apple-system,"Noto Sans CJK SC",sans-serif}
.wrap{max-width:1200px;margin:0 auto;padding:14px 18px}
h1{font-size:17px;margin:0}
.top{display:flex;align-items:center;gap:10px;margin-bottom:2px}
.dot{width:9px;height:9px;border-radius:50%;background:#f85149;display:inline-block}
.dot.on{background:#3fb950;box-shadow:0 0 8px #3fb950}
.sub{color:#8b949e;font-size:12px;margin:0 0 12px}
.grid{display:grid;gap:12px;grid-template-columns:1fr 1fr 1fr}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:10px 14px}
.box h2{font-size:11px;color:#8b949e;margin:0 0 6px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:2px 0;font-variant-numeric:tabular-nums}
.r span:first-child{color:#8b949e}
.ok{color:#3fb950}.bad{color:#f85149}.big{font-size:17px;font-weight:600}
#stop{width:100%;padding:16px;font-size:22px;font-weight:700;letter-spacing:5px;color:#fff;
  background:#c62828;border:none;border-radius:9px;cursor:pointer;box-shadow:0 4px 0 #7f1d1d;transition:.08s}
#stop:hover{background:#e53935}#stop:active{transform:translateY(3px);box-shadow:0 1px 0 #7f1d1d}
#stop:disabled{background:#5a1f1f;color:#bbb;cursor:wait;box-shadow:none}
#stopmsg{margin-top:7px;font-size:12px;min-height:18px;color:#8b949e}
#stopmsg.ok{color:#3fb950}#stopmsg.bad{color:#f85149}
#cv{width:100%;height:520px;display:block;background:#080b0f;border-radius:8px;
  border:1px solid #2a313a;cursor:grab}
#cv:active{cursor:grabbing}
.viewbar{display:flex;align-items:center;gap:14px;color:#8b949e;font-size:12px;margin:10px 0 8px}
.viewbar button{background:#222831;color:#c9d1d9;border:1px solid #2a313a;border-radius:6px;
  padding:4px 10px;cursor:pointer;font-size:12px}
.viewbar button:hover{background:#2d3540}
.warn{background:#2a1a1a;border:1px solid #7f1d1d;color:#ffb4ab;padding:8px 12px;
  border-radius:8px;margin:10px 0;font-size:12px;display:none}
</style></head><body><div class="wrap">
<div class="top"><h1>A3D 远程监视</h1><span class="dot" id="dot"></span>
  <span id="conn" class="sub" style="margin:0">连接中</span></div>
<p class="sub">板子 <b id="board">--</b> · 收包 <b id="rx">0</b> · 更新 <b id="upd">--</b></p>

<div class="grid">
  <div class="box">
    <h2>紧急停机</h2>
    <button id="stop">紧 急 停 机</button>
    <div id="stopmsg">点击立即向底盘发送停止指令（S）</div>
  </div>
  <div class="box"><h2>GNSS</h2>
    <div class="r"><span>定位</span><span class="big" id="fix">--</span></div>
    <div class="r"><span>卫星 可见/使用</span><span id="sats">--</span></div>
    <div class="r"><span>纬度 / 经度</span><span id="ll">--</span></div>
    <div class="r"><span>海拔 / HDOP</span><span id="alt">--</span></div>
    <div class="r"><span>天线</span><span id="ant">--</span></div>
  </div>
  <div class="box"><h2>底盘 / 雷达</h2>
    <div class="r"><span>state</span><span class="big" id="cs">--</span></div>
    <div class="r"><span>yaw</span><span id="cyaw">--</span></div>
    <div class="r"><span>点云</span><span id="lh">--</span></div>
    <div class="r"><span>IMU</span><span id="li">--</span></div>
  </div>
</div>

<div class="warn" id="warn"></div>

<div class="viewbar">
  <b style="color:#e6edf3">3D 点云</b>
  <span id="cinfo">等待点云…</span>
  <button id="btnreset">复位视角</button>
  <button id="btnfollow">俯视</button>
  <span>拖拽旋转 · 滚轮缩放</span>
</div>
<canvas id="cv"></canvas>
</div>

<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);

/* ---------------- 状态卡 ---------------- */
async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const p=d.state||{}, g=p.gnss||{}, c=p.chassis||{}, l=p.lidar||{};
    $('dot').className='dot'+(d.online?' on':'');
    $('conn').textContent=d.online?'在线':'断开（等板子数据）';
    $('board').textContent=d.board||'--';
    $('rx').textContent=d.rx;
    $('upd').textContent=d.age_s===null?'--':d.age_s+' s 前';
    $('fix').textContent=g.fix||'--';
    $('fix').className='big '+((g.fix&&g.fix!=='未定位'&&g.fix!=='--')?'ok':'bad');
    $('sats').textContent=(g.sats??'--')+' / '+(g.used??'--');
    $('ll').textContent=(g.lat===null||g.lat===undefined?'--':g.lat.toFixed(6))+' / '+
                        (g.lon===null||g.lon===undefined?'--':g.lon.toFixed(6));
    $('alt').textContent=n(g.alt,1)+' m / '+n(g.hdop,1);
    $('ant').textContent=g.antenna||'--';
    $('cs').textContent=c.state===undefined?'--':'state='+c.state;
    $('cyaw').textContent=n(c.yaw,1)+'°';
    const lr=l.lidar||{}, li=l.imu||{};
    $('lh').textContent=n(lr.hz,1)+' Hz';
    $('li').textContent=n(li.hz,1)+' Hz';
    const errs=(p.errs||[]).filter(Boolean);
    $('warn').style.display=errs.length?'block':'none';
    $('warn').textContent=errs.join(' · ');
  }catch(e){ $('dot').className='dot'; $('conn').textContent='与本地服务断开'; }
}
$('stop').onclick=async()=>{
  const b=$('stop'), m=$('stopmsg');
  b.disabled=true; m.className=''; m.textContent='正在发送停止指令…';
  try{
    const r=await (await fetch('/estop',{method:'POST'})).json();
    const at=new Date().toLocaleTimeString();
    if(r.ok){ m.className='ok';
      m.textContent='✔ 已发送（'+at+'）底盘回复：'+((r.reply&&r.reply.join(' '))||'无回显'); }
    else{ m.className='bad'; m.textContent='✘ 停机失败（'+at+'）：'+(r.error||JSON.stringify(r)); }
  }catch(e){ m.className='bad'; m.textContent='✘ 请求失败：'+e; }
  b.disabled=false;
};

/* ---------------- WebGL 点云查看器 ---------------- */
const cv=$('cv');
const gl=cv.getContext('webgl',{antialias:true});
let prog=null, buf=null, count=0, viewVersion=-1;
let cam={yaw:0.6, pitch:0.75, dist:16, target:[0,0,0]};

function initGL(){
  if(!gl) return;
  const vs='attribute vec3 p;attribute float h;uniform mat4 m;uniform float s;'+
           'varying float vh;void main(){vh=h;gl_Position=m*vec4(p*s,1.0);gl_PointSize=2.4;}';
  const fs='precision mediump float;varying float vh;'+
           'void main(){float t=clamp((vh+1.0)*0.5,0.0,1.0);'+
           'vec3 c=mix(vec3(0.25,0.55,1.0),vec3(1.0,0.72,0.25),t);gl_FragColor=vec4(c,0.95);}';
  function mk(t,src){const sh=gl.createShader(t);gl.shaderSource(sh,src);gl.compileShader(sh);
    if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))console.error(gl.getShaderInfoLog(sh));return sh;}
  prog=gl.createProgram();
  gl.attachShader(prog,mk(gl.VERTEX_SHADER,vs));
  gl.attachShader(prog,mk(gl.FRAGMENT_SHADER,fs));
  gl.linkProgram(prog); gl.useProgram(prog);
  buf=gl.createBuffer();
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0.03,0.04,0.06,1.0);
}

const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const norm=a=>{const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];};
function perspective(fovy,aspect,near,far){
  const f=1/Math.tan(fovy/2), nf=1/(near-far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}
function lookAt(eye,ctr,up){
  const z=norm(sub(eye,ctr)), x=norm(cross(up,z)), y=cross(z,x);
  return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0,
    -dot(x,eye),-dot(y,eye),-dot(z,eye),1]);
}
function mul4(a,b){const o=new Float32Array(16);
  for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;
    for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k]; o[i*4+j]=s;} return o;}

function draw(){
  if(!gl||!prog) return;
  const w=cv.clientWidth, h=cv.clientHeight;
  if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;}
  gl.viewport(0,0,w,h); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  if(count){
    const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
    const eye=[cam.target[0]+cam.dist*cp*Math.sin(cam.yaw),
               cam.target[1]+cam.dist*sp,
               cam.target[2]+cam.dist*cp*Math.cos(cam.yaw)];
    const proj=perspective(0.9,w/h,0.1,600);
    const view=lookAt(eye,cam.target,[0,1,0]);
    gl.uniformMatrix4fv(gl.getUniformLocation(prog,'m'),false,mul4(proj,view));
    gl.uniform1f(gl.getUniformLocation(prog,'s'),1.0);
    gl.drawArrays(gl.POINTS,0,count);
  }
  requestAnimationFrame(draw);
}

async function pullCloud(){
  try{
    const info=await (await fetch('/cloud_info')).json();
    if(info.err){ $('cinfo').textContent='点云：'+info.err; return; }
    if(info.version===viewVersion) return;
    const ab=await (await fetch('/cloud.bin')).arrayBuffer();
    const f=new Float32Array(ab);
    const nPts=f.length/3;
    if(!nPts){ $('cinfo').textContent='点云为空'; return; }
    let zmin=1e9,zmax=-1e9;
    for(let i=0;i<nPts;i++){const z=f[i*3+1]; if(z<zmin)zmin=z; if(z>zmax)zmax=z;}
    const span=Math.max(0.5,zmax-zmin);
    const arr=new Float32Array(nPts*4);
    for(let i=0;i<nPts;i++){
      arr[i*4]=f[i*3]; arr[i*4+1]=f[i*3+1]; arr[i*4+2]=f[i*3+2];
      arr[i*4+3]=(f[i*3+1]-zmin)/span*2-1;
    }
    gl.bindBuffer(gl.ARRAY_BUFFER,buf);
    gl.bufferData(gl.ARRAY_BUFFER,arr,gl.STATIC_DRAW);
    const pl=gl.getAttribLocation(prog,'p'), hl=gl.getAttribLocation(prog,'h');
    gl.enableVertexAttribArray(pl); gl.vertexAttribPointer(pl,3,gl.FLOAT,false,16,0);
    gl.enableVertexAttribArray(hl); gl.vertexAttribPointer(hl,1,gl.FLOAT,false,16,12);
    count=nPts;
    viewVersion=info.version;
    $('cinfo').textContent=nPts+' 点 · 体素去重 · 更新 '+
      (info.t?new Date(info.t*1000).toLocaleTimeString():'--');
  }catch(e){}
}

let drag=null;
cv.addEventListener('mousedown',e=>{drag=[e.clientX,e.clientY];});
window.addEventListener('mouseup',()=>{drag=null;});
window.addEventListener('mousemove',e=>{
  if(!drag)return;
  cam.yaw-=(e.clientX-drag[0])*0.006;
  cam.pitch=Math.max(-1.45,Math.min(1.45,cam.pitch+(e.clientY-drag[1])*0.006));
  drag=[e.clientX,e.clientY];
});
cv.addEventListener('wheel',e=>{e.preventDefault();
  cam.dist=Math.max(1.5,Math.min(150,cam.dist*(1+Math.sign(e.deltaY)*0.12)));},{passive:false});
$('btnreset').onclick=()=>{cam={yaw:0.6,pitch:0.75,dist:16,target:[0,0,0]};};
$('btnfollow').onclick=()=>{cam={yaw:0.0,pitch:1.45,dist:18,target:[0,0,0]};};

initGL(); draw();
tick(); setInterval(tick,1000);
pullCloud(); setInterval(pullCloud,2000);
</script></body></html>
"""


# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _reply(self, code, body: bytes, ctype: str) -> None:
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
        elif path == "/cloud_info":
            self._reply(200, json.dumps(cloud_info()).encode(), "application/json")
        elif path == "/cloud.bin":
            with LOCK:
                xyz = CLOUD["xyz"]
            data = b"" if xyz is None else np.ascontiguousarray(
                xyz, dtype="<f4").tobytes()
            self._reply(200, data, "application/octet-stream")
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
                STATE["estop"] = (time.strftime("%H:%M:%S")
                                  + (" 成功" if result.get("ok") else " 失败"))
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
    ap = argparse.ArgumentParser(
        description="PC 侧 Web UI（状态 + 紧急停机 + 3D 点云）")
    ap.add_argument("-p", "--port", type=int, default=8099)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--board", default="", help="板子 IP（默认从数据包自动学）")
    ap.add_argument("--board-port", type=int, default=8080)
    ap.add_argument("--cloud-topic", default="/cloud_registered")
    ap.add_argument("--voxel", type=float, default=0.12, help="点云去重体素（米）")
    ap.add_argument("--rate-div", type=int, default=5, help="每 N 帧取 1 帧")
    ap.add_argument("--max-points", type=int, default=250000)
    ap.add_argument("--no-cloud", action="store_true", help="不订阅点云")
    a = ap.parse_args()
    BOARD_PORT = a.board_port
    BOARD_FIXED = a.board

    if not a.no_cloud:
        threading.Thread(target=cloud_watch,
                         args=(a.cloud_topic, a.voxel, a.rate_div, a.max_points),
                         daemon=True).start()

    httpd = ThreadingHTTPServer((a.bind, a.port), Handler)
    httpd.daemon_threads = True
    ip = local_ip()
    print(f"浏览器打开： http://{ip}:{a.port}/   （本机也可 http://127.0.0.1:{a.port}/）")
    print("在开发板上执行：")
    print(f"  python3 web_ui.py --push-to http://{ip}:{a.port}/push")
    if not a.no_cloud:
        print(f"点云订阅：{a.cloud_topic}（voxel={a.voxel} m, 每 {a.rate_div} 帧取 1）")
    print(flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
