import sys, math, sqlite3, json, bisect
import numpy as np
sys.path.insert(0, 'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from a3d_nav import a3d_core as core

def cloud_to_xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
    out = np.empty((n, 3), np.float32)
    for i, ax in enumerate(('x', 'y', 'z')):
        out[:, i] = np.ndarray((n,), dtype='<f4', buffer=buf, offset=off[ax], strides=(m.point_step,))
    return out

db = sys.argv[1]
con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
names = {tid: name for tid, name in con.execute('select id,name from topics')}
def tid(t): return [k for k, n in names.items() if n == t][0]
frames = con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/ssmap")} order by timestamp').fetchall()
stat = con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/status")} order by timestamp').fetchall()
con.close()
stmap = {}
for ts, d in stat:
    try: stmap[ts] = json.loads(ser.deserialize_message(bytes(d), String).data)
    except Exception: pass
stts = sorted(stmap)

p = core.A3DParams(dbscan_enabled=True)
def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

from collections import Counter
fb_hist = Counter(); cell0_reason = Counter(); cell1_reason = Counter()
pitchstats = []
for k in range(0, len(frames), max(1, len(frames)//40)):
    ts, data = frames[k]
    m = ser.deserialize_message(bytes(data), PointCloud2)
    P = cloud_to_xyz(m); P = P[np.isfinite(P).all(axis=1)]
    i = min(bisect.bisect_left(stts, ts), len(stts)-1)
    d = stmap[stts[i]]
    yaw = float(d.get('yaw') or 0.0)
    bearing = wrap(math.atan2(float(d['goal'][1]) - float(d.get('y') or 0),
                              float(d['goal'][0]) - float(d.get('x') or 0)) - yaw)
    dxy = P[:, :2] - np.array([float(d.get('x') or 0), float(d.get('y') or 0)])
    c, s_ = math.cos(yaw), math.sin(yaw)
    Pr = np.stack([c*dxy[:,0] + s_*dxy[:,1], -s_*dxy[:,0] + c*dxy[:,1], P[:,2]], axis=1)
    rr = np.hypot(Pr[:,0], Pr[:,1]); Pr = Pr[(rr >= 0.5) & (rr <= 12.0)]
    key = np.rint(Pr / 0.20).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True); P = Pr[np.sort(idx)]
    r = core.evaluate(P, p, bearing, collect_debug=True)
    for s in range(24):
        fb = int(r.first_bad[s]); fb_hist[fb] += 1
        for kk, cnt_name in ((0, cell0_reason), (1, cell1_reason)):
            if int(r.counts[s, kk]) < p.min_points:
                cnt_name['too_few_points'] += 1
            elif r.ti[s, kk] <= 1e-9:
                if abs(float(r.pa[s, kk]) - math.pi/2) < 1e-6:
                    cnt_name['vertical(>=0.45m)'] += 1
                else:
                    cnt_name['slope_out_of_domain'] += 1
            else:
                cnt_name['ok'] += 1
                pitchstats.append(math.degrees(float(r.pa[s, kk])))

print('first_bad distribution (0..5, 5 = no truncation):')
tot = sum(fb_hist.values())
for k in sorted(fb_hist):
    print(f'   first_bad={k}: {fb_hist[k]:5d}  ({fb_hist[k]/tot:5.1%})')
print()
print('cell0 outcome:', dict(cell0_reason))
print('cell1 outcome:', dict(cell1_reason))
if pitchstats:
    a = np.array(pitchstats)
    print(f'usable-cell pitch: med={np.median(a):.2f}deg  p5={np.percentile(a,5):.2f}  p95={np.percentile(a,95):.2f}')
