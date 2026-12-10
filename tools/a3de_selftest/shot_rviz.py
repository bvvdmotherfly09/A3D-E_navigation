#!/usr/bin/env python3
"""回放 bag → rviz2 → 自动截图（论文用），**不靠眼睛**：像素统计闭环调相机。

为什么这么写
------------
截图这件事在本机有两道坎：
  1. 桌面是 Wayland，`ffmpeg x11grab` 抓整屏是**全黑**（合成器不把内容放进 X root），
     但 `xwd` 抓**单个 X11 窗口**是好用的 —— 所以走 `xwd -id <渲染面板子窗口>`；
  2. 没人能"看"一眼判断角度好不好，所以把"取景"变成可算的东西：
     - 先从 bag 离线算出场景包围盒（点云 1–99 分位 + 轨迹 + 目标点）
     - 起 rviz 抓一张，用**高饱和像素的包围盒**当"内容框"
       （网格是灰的、背景是灰的、文字是白的 —— 只有点云/标记是彩色的）
     - 按 内容像素 / 目标像素 直接缩放 Distance，按内容中心偏移修 Focal Point，
       迭代 2–4 次就收敛

用法::

    shot_rviz.py <bag目录> <输出目录> [--views main,low,top] [--rate 2.0]
    shot_rviz.py <bag目录> <out> --bg light        # 白底（印刷用）
    shot_rviz.py <bag目录> <out> --keep            # 截完不停回放，方便手工再调

产物：`<out>/<view>.png` + `<out>/manifest.json`（相机参数 + 场景包围盒，
图注直接引用这些数）。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
ANALYSIS = os.path.join(ROOT, 'experiments', '2026-11-30_outdoor', 'analysis')
TPL_3D = os.path.join(ANALYSIS, 'localmap3d.rviz')
TPL_2D = os.path.join(ANALYSIS, 'localmap.rviz')


# --------------------------------------------------------------------- 工具
def sh(cmd, **kw):
    return subprocess.run(cmd, shell=isinstance(cmd, str), capture_output=True,
                          text=True, **kw)


def find_db(bag: str) -> str:
    d = os.path.join(bag, 'bag') if os.path.isdir(os.path.join(bag, 'bag')) else bag
    for n in sorted(os.listdir(d)):
        if n.endswith('.db3'):
            return os.path.join(d, n)
    raise SystemExit(f'{bag} 里没有 .db3')


# ----------------------------------------------------------------- 场景几何
def load_scene(bag: str, z_keep=(-1.0, 4.0), radius=25.0):
    """从 bag 算包围盒：点云(裁剪后) + 轨迹 + 目标。"""
    import sqlite3
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from sensor_msgs.msg import PointCloud2

    db = find_db(bag)
    con = sqlite3.connect(db)
    tp = {n: i for i, n in con.execute('select id, name from topics')}

    def one(topic):
        row = con.execute('select data from messages where topic_id=? '
                          'order by timestamp desc limit 1', (tp[topic],)).fetchone()
        return row[0] if row else None

    frame = 'enu'
    if '/a3d/status' in tp:
        try:
            d = json.loads(deserialize_message(one('/a3d/status'), String).data)
            frame = d.get('odom_frame') or 'enu'
        except Exception:                              # noqa: BLE001
            pass

    cloud = None
    for tok in ('/a3d/local_map', '/a3d/ssmap'):
        if tok not in tp:
            continue
        m = deserialize_message(one(tok), PointCloud2)
        n = int(m.width) * int(m.height)
        if n == 0:
            continue
        off = {f.name: f.offset for f in m.fields}
        step = int(m.point_step)
        cols = [np.ndarray((n,), dtype=np.float32, buffer=m.data,
                           offset=off[a], strides=(step,)) for a in 'xyz']
        pts = np.stack(cols, 1)
        pts = pts[np.isfinite(pts).all(1)]
        if radius > 0:
            pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= radius]
        pts = pts[(pts[:, 2] >= z_keep[0]) & (pts[:, 2] <= z_keep[1])]
        if len(pts):
            cloud = pts
            break

    trail, goal = [], None
    if '/a3d/status' in tp:
        for (b,) in con.execute('select data from messages where topic_id=? '
                               'order by timestamp', (tp['/a3d/status'],)):
            try:
                d = json.loads(deserialize_message(b, String).data)
            except Exception:                          # noqa: BLE001
                continue
            x, y = d.get('x'), d.get('y')
            if x is not None and y is not None:
                if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.05:
                    trail.append((float(x), float(y)))
            if isinstance(d.get('goal'), (list, tuple)) and len(d['goal']) >= 2:
                goal = (float(d['goal'][0]), float(d['goal'][1]))
    con.close()
    trail = np.asarray(trail, dtype=float).reshape(-1, 2)

    xs = []
    for arr in ([cloud[:, 0]] if cloud is not None else []) + \
               ([trail[:, 0]] if len(trail) else []):
        xs.append(np.asarray(arr, dtype=float))
    ys = []
    for arr in ([cloud[:, 1]] if cloud is not None else []) + \
               ([trail[:, 1]] if len(trail) else []):
        ys.append(np.asarray(arr, dtype=float))
    if not xs:
        raise SystemExit('bag 里既没有点云也没有位姿')
    ax, ay = np.concatenate(xs), np.concatenate(ys)
    lo_x, hi_x = np.percentile(ax, [1, 99])
    lo_y, hi_y = np.percentile(ay, [1, 99])
    if goal is not None:
        lo_x, hi_x = min(lo_x, goal[0]), max(hi_x, goal[0])
        lo_y, hi_y = min(lo_y, goal[1]), max(hi_y, goal[1])
    zc = float(np.median(cloud[:, 2])) if cloud is not None else 0.0
    center = ((lo_x + hi_x) / 2.0, (lo_y + hi_y) / 2.0, zc + 0.6)
    span = max(hi_x - lo_x, hi_y - lo_y, 4.0)
    return {
        'frame': frame, 'cloud_n': int(len(cloud)) if cloud is not None else 0,
        'trail_n': int(len(trail)), 'goal': goal, 'center': center,
        'bbox': [float(lo_x), float(hi_x), float(lo_y), float(hi_y)],
        'span_m': float(span), 'z_median': zc,
        'cloud': cloud, 'trail': trail,
    }


# ------------------------------------------------------------------ rviz 配置
def make_cfg(scene, out_cfg, *, view, distance=None, focal=None, yaw=0.72,
             pitch=0.62, bg='dark', cloud_topic='/a3d/shot_cloud',
             template=None, scale=None):
    bg_col = '"255; 255; 255"' if bg == 'light' else '"48; 48; 48"'
    src = template or (TPL_3D if view != 'top' else TPL_2D)
    txt = open(src, encoding='utf-8').read()
    txt = txt.replace('Value: /a3d/ssmap', f'Value: {cloud_topic}')
    txt = re.sub(r'Fixed Frame: \S+', f"Fixed Frame: {scene['frame']}", txt)
    txt = re.sub(r'Background Color: .*', f'Background Color: {bg_col}', txt)
    txt = re.sub(r'Hide Left Dock: \w+', 'Hide Left Dock: true', txt)
    txt = re.sub(r'Hide Right Dock: \w+', 'Hide Right Dock: true', txt)
    txt = re.sub(r'Hide Bottom Dock: \w+', 'Hide Bottom Dock: true', txt)
    if view == 'top':
        if scale is None:
            scale = scene['span_m'] / 0.86
        txt = re.sub(r'(?m)^      Scale: .*', f'      Scale: {scale:.2f}', txt)
        txt = re.sub(r'(?m)^      X: .*', f"      X: {focal[0]:.3f}", txt)
        txt = re.sub(r'(?m)^      Y: .*', f"      Y: {focal[1]:.3f}", txt)
    else:
        txt = re.sub(r'(?m)^      Distance: .*', f'      Distance: {distance:.3f}',
                     txt)
        txt = re.sub(r'(?m)^      Pitch: .*', f'      Pitch: {pitch:.4f}', txt)
        txt = re.sub(r'(?m)^      Yaw: .*', f'      Yaw: {yaw:.4f}', txt)
        txt = re.sub(r'(?m)^        X: .*', f'        X: {focal[0]:.3f}', txt)
        txt = re.sub(r'(?m)^        Y: .*', f'        Y: {focal[1]:.3f}', txt)
        txt = re.sub(r'(?m)^        Z: .*', f'        Z: {focal[2]:.3f}', txt)
    # 论文图：点画大一点（默认 3–4 px 在 1300 px 宽的图里太稀），按 Z 上色
    # （AxisColor 已在模板里）。俯视图用略小一点，否则地面薄片会糊成一片。
    size = 5 if view == 'top' else 7
    txt = re.sub(r'Size \(Pixels\): \d+', f'Size (Pixels): {size}', txt)
    open(out_cfg, 'w', encoding='utf-8').write(txt)
    return out_cfg


# --------------------------------------------------------------- 起停 rviz2
class Rviz:
    def __init__(self, cfg, display, qt='xcb'):
        self.cfg = cfg
        self.display = display
        self.qt = qt
        self.p = None

    def start(self):
        env = dict(os.environ, DISPLAY=self.display, QT_QPA_PLATFORM=self.qt,
                   LIBGL_ALWAYS_SOFTWARE=os.environ.get('LIBGL_ALWAYS_SOFTWARE', ''))
        env.pop('LIBGL_ALWAYS_SOFTWARE')
        self.log = tempfile.NamedTemporaryFile(
            'w+', prefix='rviz_shot_', suffix='.log', delete=False)
        self.p = subprocess.Popen(
            ['rviz2', '-d', self.cfg, '--ros-args', '-p', 'use_sim_time:=true'],
            env=env, stdout=self.log, stderr=subprocess.STDOUT)
        return self.p

    def stop(self):
        if self.p and self.p.poll() is None:
            self.p.send_signal(signal.SIGTERM)
            try:
                self.p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.p.kill()
        self.p = None

    def window(self, timeout=25.0):
        """返回 (渲染面板 window id, 宽, 高)。

        rviz2 的主窗口下面挂着一个 3D 渲染面板子窗口（`xwininfo -id <frame>
        -tree` 里能看到），抓它就没有两侧的 Displays/Views 面板，省得再裁剪。
        取「除主窗口外面积最大的那个」。
        """
        end = time.time() + timeout
        while time.time() < end:
            r = sh(f'DISPLAY={self.display} xwininfo -root -tree')
            frame = None
            for line in r.stdout.splitlines():
                if 'RViz' in line:
                    m = re.search(r'(0x[0-9a-f]+)', line)
                    if m:
                        frame = m.group(0)
            if frame:
                r2 = sh(f'DISPLAY={self.display} xwininfo -id {frame} -tree')
                cands = []
                for m in re.finditer(r'(0x[0-9a-f]+).*?(\d+)x(\d+)[+-]', r2.stdout):
                    wid, w, h = m.group(1), int(m.group(2)), int(m.group(3))
                    if wid == frame or w < 400 or h < 300:
                        continue
                    cands.append((w * h, w, h, wid))
                if cands:
                    _, w, h, wid = max(cands)
                    return wid, w, h
                m = re.search(r'(\d+)x(\d+)[+-]', r.stdout.split(frame)[-1])
                if m:
                    return frame, int(m.group(1)), int(m.group(2))
            time.sleep(0.7)
        raise SystemExit('等不到 rviz 窗口（看 /tmp/rviz_shot_*.log）')


def capture(win_id, out_png, display):
    xwd = out_png + '.xwd'
    r = sh(f'DISPLAY={display} xwd -silent -id {win_id} -out {xwd}')
    if not os.path.isfile(xwd) or os.path.getsize(xwd) < 1000:
        raise SystemExit(f'xwd 失败: {r.stderr[:300]}')
    r = sh(f'ffmpeg -loglevel error -y -i {xwd} {out_png}')
    os.unlink(xwd)
    if not os.path.isfile(out_png):
        raise SystemExit(f'xwd→png 失败: {r.stderr[:300]}')
    return out_png


def analyze(png):
    """内容框 = 高饱和像素的包围盒（网格灰、背景灰、文字白都会被排除）。"""
    from PIL import Image
    im = np.asarray(Image.open(png).convert('RGB')).astype(np.int16)
    h, w, _ = im.shape
    mx, mn = im.max(2), im.min(2)
    sat = mx - mn
    mask = (sat >= 18) & (mx >= 40)
    n = int(mask.sum())
    if n < 50:
        return {'w': w, 'h': h, 'n': n, 'none': True,
                'fw': 0.0, 'fh': 0.0, 'cx': 0.0, 'cy': 0.0}
    ys, xs = np.nonzero(mask)
    x0, x1, y0, y1 = xs.min(), xs.max(), ys.min(), ys.max()
    return {
        'w': w, 'h': h, 'n': n, 'none': False,
        'fw': float((x1 - x0 + 1) / w), 'fh': float((y1 - y0 + 1) / h),
        'cx': float(((x0 + x1) / 2) / w - 0.5),
        'cy': float(((y0 + y1) / 2) / h - 0.5),
        'px_per_m': None,
    }


# ------------------------------------------------------------------ 相机拟合
def basis(yaw, pitch):
    """rviz Orbit：相机在 focal + d*(dir)，dir 由 yaw/pitch 决定（z 轴朝上）。"""
    d = np.array([math.cos(pitch) * math.cos(yaw),
                  math.cos(pitch) * math.sin(yaw),
                  math.sin(pitch)], dtype=float)
    view = -d
    right = np.cross(view, np.array([0.0, 0.0, 1.0]))
    nr = np.linalg.norm(right)
    right = right / nr if nr > 1e-9 else np.array([1.0, 0.0, 0.0])
    up = np.cross(right, view)
    return d, view, right, up


def fit_view(scene, out_png, *, name='main', display=':0', bg='dark',
             yaw_deg=42.0, pitch_deg=28.0, target=0.62, tries=5,
             cloud_topic='/a3d/shot_cloud', fixed_cfg=None):
    focal = list(scene['center'])
    span = scene['span_m']
    yaw = math.radians(yaw_deg)
    pitch = math.radians(pitch_deg)
    distance = span * 1.9
    hist = []
    for it in range(tries):
        if fixed_cfg:
            cfg = fixed_cfg
        else:
            cfg = make_cfg(scene, f'/tmp/shot_{name}_{it}.rviz', view=name,
                           distance=distance, focal=focal, yaw=yaw, pitch=pitch,
                           bg=bg, cloud_topic=cloud_topic)
        rv = Rviz(cfg, display)
        rv.start()
        try:
            win, ww, wh = rv.window()
            time.sleep(3.2)                       # 等点云 + 标记进来
            capture(win, out_png, display)
        finally:
            rv.stop()
        a = analyze(out_png)
        a['distance'] = distance
        a['focal'] = list(focal)
        hist.append(a)
        if a['none']:
            distance *= 0.7
            continue
        fill = max(a['fw'], a['fh'])
        px_per_m = (fill * a['w']) / span
        done = (abs(fill - target) <= 0.07
                and abs(a['cx']) <= 0.05 and abs(a['cy']) <= 0.05)
        print(f'    [{name}] try{it}: fill={fill:.2f} off=({a["cx"]:+.2f},'
              f'{a["cy"]:+.2f}) d={distance:.1f} px/m={px_per_m:.1f}'
              f'{"" if not done else "  ✔"}', flush=True)
        if done:
            return {'view': name, 'cfg': cfg, 'analyze': a,
                    'yaw_deg': yaw_deg, 'pitch_deg': pitch_deg,
                    'distance': distance, 'focal': focal, 'iterations': hist}
        # 1) 缩放：画面占比与距离成反比
        distance *= fill / target
        # 2) 居中：按像素偏移换算成世界偏移，沿相机的 right/up 移动 focal
        _d, _v, right, up = basis(yaw, pitch)
        px_per_m = (fill * a['w']) / span
        world_off = (right * (a['cx'] * a['w'] / max(1e-9, px_per_m))
                     + up * (-a['cy'] * a['h'] / max(1e-9, px_per_m)))
        focal = [focal[i] + float(world_off[i]) for i in range(3)]
    return {'view': name, 'cfg': cfg, 'analyze': hist[-1], 'yaw_deg': yaw_deg,
            'pitch_deg': pitch_deg, 'distance': distance, 'focal': focal,
            'iterations': hist}


def fit_top(scene, out_png, *, display=':0', bg='dark',
            cloud_topic='/a3d/shot_cloud', target=0.80, tries=4):
    """俯视（TopDownOrtho）。

    实测 `Scale` 不是"视口宽度 = Scale 米"，而是**放大倍数**（px/m ∝ Scale）：
    Scale=19.6 → 24.6 px/m，Scale=7.2 → 9.5 px/m，比值 2.6 ≈ 19.6/7.2。
    所以画面占比 ∝ Scale。闭环：量占比 → Scale *= target/fill；
    中心偏移按视口米数改 X/Y（屏幕 y 向下 = 世界 −y）。
    """
    focal = list(scene['center'])
    span = scene['span_m']
    scale = span / 0.86
    res = None
    for it in range(tries):
        cfg = make_cfg(scene, f'/tmp/shot_top_{it}.rviz', view='top',
                       focal=focal, bg=bg, cloud_topic=cloud_topic, scale=scale)
        rv = Rviz(cfg, display)
        rv.start()
        try:
            win, ww, wh = rv.window()
            time.sleep(3.2)
            capture(win, out_png, display)
        finally:
            rv.stop()
        a = analyze(out_png)
        fill = max(a['fw'], a['fh']) if not a['none'] else 0.0
        done = (not a['none'] and abs(fill - target) <= 0.08
                and abs(a['cx']) <= 0.04 and abs(a['cy']) <= 0.04)
        print(f'    [top] try{it}: fill={fill:.2f} off=({a["cx"]:+.2f},'
              f'{a["cy"]:+.2f}) scale={scale:.1f}{"  ✔" if done else ""}',
              flush=True)
        res = {'view': 'top', 'cfg': cfg, 'analyze': a,
               'scale': scale, 'focal': focal}
        if done:
            return res
        if a['none']:
            scale *= 0.7
            continue
        # 视口实际覆盖的米数（横/纵），用来换算中心偏移
        px_per_m = (fill * a['w']) / span
        vw = a['w'] / max(1e-9, px_per_m)
        vh = a['h'] / max(1e-9, px_per_m)
        focal[0] += a['cx'] * vw
        focal[1] -= a['cy'] * vh
        # 实测：rviz2 的 TopDownOrtho.Scale 是**放大倍数**，px/m ∝ Scale
        # （19.6→24.6 px/m，7.2→9.5 px/m）。所以画面占比 ∝ Scale，要变大就乘。
        scale *= target / fill
    return res


# ---------------------------------------------------------------------- main
def start_replay(bag, rate, topics=None, extra=()):
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1')
    cmd = ['ros2', 'bag', 'play', '--loop', '--rate', str(rate),
           '--clock', '100']
    if topics:
        cmd += ['--topics'] + list(topics)
    cmd.append(os.path.join(bag, 'bag') if os.path.isdir(
        os.path.join(bag, 'bag')) else bag)
    log = tempfile.NamedTemporaryFile('w+', prefix='shot_play_', delete=False)
    p = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT,
                         start_new_session=True)
    return p


def start_node(script, *args):
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1')
    log = tempfile.NamedTemporaryFile('w+', prefix='shot_node_', delete=False)
    p = subprocess.Popen([sys.executable, script, *args], env=env,
                         stdout=log, stderr=subprocess.STDOUT,
                         start_new_session=True)
    return p


def main() -> int:
    ap = argparse.ArgumentParser(description='回放 bag 并自动截图（论文用）')
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--views', default='main,low,top')
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--bg', default='dark', choices=('dark', 'light'))
    ap.add_argument('--display', default=os.environ.get('DISPLAY', ':0'))
    ap.add_argument('--warmup', type=float, default=0.0,
                    help='等回放跑多久再截（默认自动 = 时长/rate + 4 s）')
    ap.add_argument('--keep', action='store_true')
    ap.add_argument('--prefix', default='')
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    scene = load_scene(a.bag)
    dur = 0.0
    try:
        import yaml
        meta = yaml.safe_load(open(os.path.join(a.bag, 'bag', 'metadata.yaml')))
        dur = meta['rosbag2_bagfile_information']['duration']['nanoseconds'] / 1e9
    except Exception:                                   # noqa: BLE001
        pass
    print(f'场景: frame={scene["frame"]} 点云 {scene["cloud_n"]} pts '
          f'轨迹 {scene["trail_n"]} 点 目标 {scene["goal"]}')
    print(f'      包围盒 x[{scene["bbox"][0]:.1f},{scene["bbox"][1]:.1f}] '
          f'y[{scene["bbox"][2]:.1f},{scene["bbox"][3]:.1f}] '
          f'span={scene["span_m"]:.1f} m  中心=({scene["center"][0]:.1f},'
          f'{scene["center"][1]:.1f})')

    play = start_replay(a.bag, a.rate)
    marker = start_node(os.path.join(ANALYSIS, 'robot_marker.py'),
                        '--frame', scene['frame'], '--r-min', '0.6',
                        '--r-max', '6.0')
    cloudf = start_node(os.path.join(HERE, 'shot_cloud.py'),
                        '--z-min', '-1.0', '--z-max', '4.0', '--radius', '25')
    procs = [play, marker, cloudf]
    results = []
    try:
        warm = a.warmup if a.warmup > 0 else (dur / max(0.1, a.rate) + 4.0)
        print(f'等回放跑完一圈（{warm:.0f} s）再截…', flush=True)
        time.sleep(warm)
        for name in [v.strip() for v in a.views.split(',') if v.strip()]:
            png = os.path.join(a.out, f'{a.prefix}{name}.png')
            if name == 'top':
                r = fit_top(scene, png, display=a.display, bg=a.bg)
            elif name == 'low':
                r = fit_view(scene, png, name='low', display=a.display,
                             bg=a.bg, yaw_deg=38.0, pitch_deg=12.0,
                             target=0.68)
            else:
                r = fit_view(scene, png, name='main', display=a.display,
                             bg=a.bg, yaw_deg=42.0, pitch_deg=28.0,
                             target=0.62)
            r['png'] = png
            r.pop('iterations', None)
            results.append(r)
            from PIL import Image
            print(f'  ✔ {png}  {Image.open(png).size}', flush=True)
    finally:
        if not a.keep:
            for p in procs:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except Exception:                       # noqa: BLE001
                    pass
        # 每个前缀一份 manifest（原来是单一 manifest.json 里 append，
        # 跑第二个 bag 时会把上一个 bag 的条目混在一起，实测踩过一次）。
        tag = (a.prefix.rstrip('_') or 'bag')
        manifest = os.path.join(a.out, f'manifest_{tag}.json')
        doc = {
            'bag': os.path.abspath(a.bag),
            'frame': scene['frame'],
            'duration_s': round(dur, 1),
            'goal_xy_m': scene['goal'],
            'scene': {
                'bbox_xy_m': [round(float(v), 2) for v in scene['bbox']],
                'span_m': round(scene['span_m'], 2),
                'center_xy_m': [round(float(v), 2) for v in scene['center'][:2]],
                'cloud_points_shown': scene['cloud_n'],
                'trail_points': scene['trail_n'],
            },
            'display_clip': {'z_m': [-1.0, 4.0], 'radius_m': 25.0,
                             'note': 'rviz 中显示的点云裁剪范围；'
                                     '原始 2.5D 图含树冠/天空点'},
            'replay': {'rate': a.rate, 'background': a.bg},
            'views': [dict(
                view=r['view'], png=os.path.basename(r['png']),
                fill=round(max(r['analyze']['fw'], r['analyze']['fh']), 3),
                center_offset=[round(r['analyze']['cx'], 3),
                               round(r['analyze']['cy'], 3)],
                camera=({'type': 'Orbit', 'distance_m': round(r['distance'], 2),
                         'yaw_deg': r.get('yaw_deg'), 'pitch_deg': r.get('pitch_deg'),
                         'focal_point': [round(float(v), 2) for v in r['focal']]}
                        if r['view'] != 'top' else
                        {'type': 'TopDownOrtho',
                         'scale': round(float(r.get('scale', 0.0)), 1),
                         'center_xy': [round(float(v), 2)
                                       for v in r['focal'][:2]]}),
            ) for r in results],
        }
        json.dump(doc, open(manifest, 'w'), indent=2, ensure_ascii=False)
        print(f'manifest → {manifest}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
