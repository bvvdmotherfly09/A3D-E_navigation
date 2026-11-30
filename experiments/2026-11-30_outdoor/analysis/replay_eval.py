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
        o = off[ax]
        out[:, i] = np.ndarray(shape=(n,), dtype='<f4', buffer=buf, offset=o, strides=(m.point_step,))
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
    except Exception as e: pass
stts = sorted(stmap)

p = core.A3DParams(n_sectors=24, robot_width=0.57, r_min=1.0, r_max=6.0, cell_size=1.0,
                   r_pitch_up_deg=20.0, r_pitch_down_deg=12.0, r_roll_deg=10.0,
                   min_points=6, max_cell_height_range=0.45, slope_mode='directional',
                   steering_mode='sigmoid', flatness_threshold=0.92, min_path_cells=2,
                   require_near_cell=False, dbscan_enabled=True, dbscan_eps=0.35,
                   dbscan_min_samples=3, gap_threshold=0.40)

def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

print(f'{"t":>7} {"npts":>5} {"vc_off":>6} {"vc_bag":>6} {"cand":>4} {"hmed":>5} {"best":>4} | '
      f'{"geometry":>8} | causes (sectors): nodata >=6? trunc dbscan_allnoise')
tot = {}
for k in range(0, len(frames), max(1, len(frames)//10)):
    ts, data = frames[k]
    m = ser.deserialize_message(bytes(data), PointCloud2)
    P = cloud_to_xyz(m); P = P[np.isfinite(P).all(axis=1)]
    i = min(bisect.bisect_left(stts, ts), len(stts)-1)
    d = stmap[stts[i]]
    yaw = float(d.get('yaw') or 0.0); gx = float(d.get('goal')[0]); gy = float(d.get('goal')[1])
    x = float(d.get('x') or 0.0); y = float(d.get('y') or 0.0)
    bearing = wrap(math.atan2(gy - y, gx - x) - yaw)
    # ssmap is published in the MAP frame; evaluate() needs the ROBOT frame
    dxy = P[:, :2] - np.array([x, y])
    c, s_ = math.cos(yaw), math.sin(yaw)
    Pr = np.stack([c*dxy[:,0] + s_*dxy[:,1], -s_*dxy[:,0] + c*dxy[:,1], P[:,2]], axis=1)
    rr = np.hypot(Pr[:,0], Pr[:,1])
    Pr = Pr[(rr >= 0.5) & (rr <= 12.0)]
    # voxel-downsample like a3d_voxel=0.20
    key = np.rint(Pr / 0.20).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    P = Pr[np.sort(idx)]
    r = core.evaluate(P, p, bearing, collect_debug=True)
    # diagnose per sector
    n_nodata = n_trunc = n_noise = 0
    for sd in r.sector_debug:
        if sd['n_before'] == 0: n_nodata += 1; continue
        if sd['n_after'] == 0: n_noise += 1; continue
        # truncation: first_bad at index 0..2
        fb = int(r.first_bad[sd['sector']])
        if fb <= 2: n_trunc += 1
    nosector = 24 - len(r.sector_debug)
    print(f'{ts/1e9 % 100000:7.1f} {len(P):5d} {int(r.n_valid_cells):6d} {str(d.get("valid_cells")):>6} '
          f'{sum(r.candidates):4d} {np.median(r.h):5.2f} {r.best_path:4d} | '
          f'{"":>8} | empty_corridor={nosector:2d} grid_holes={n_nodata:2d} dbscan_wiped={n_noise:2d} trunc_early={n_trunc:2d}')
