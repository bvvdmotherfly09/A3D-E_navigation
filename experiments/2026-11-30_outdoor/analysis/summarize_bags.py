#!/usr/bin/env python3
"""从导出的 CSV 生成每个 bag 的摘要（状态占比 / GNSS 跳变 / 里程计 / 地图规模）。

用法::

    python3 summarize_bags.py <csv_dir> [out_prefix]

输出 ``<out_prefix>summary.json`` 与 ``<out_prefix>summary.md``。
不需要 ROS，只要 CSV。
"""
import glob
import json
import math
import os
import sys
from collections import Counter


def read_csv(path):
    with open(path) as fh:
        head = fh.readline().strip().split(',')
        rows = []
        for line in fh:
            parts = line.rstrip('\n').split(',')
            if len(parts) != len(head):
                continue
            rows.append(dict(zip(head, parts)))
    return rows


def fnum(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def bag_summary(csv_dir, tag):
    st = read_csv(os.path.join(csv_dir, f'{tag}_status.csv'))
    od = read_csv(os.path.join(csv_dir, f'{tag}_odom_status.csv'))
    om = read_csv(os.path.join(csv_dir, f'{tag}_odom.csv'))
    gn = read_csv(os.path.join(csv_dir, f'{tag}_gnss.csv'))
    ss = read_csv(os.path.join(csv_dir, f'{tag}_ssmap_cells.csv'))
    ev = read_csv(os.path.join(csv_dir, f'{tag}_events.csv'))

    dur = max([fnum(r['t'], 0.0) for r in st + om] or [0.0])
    states = Counter(r['state'] for r in st)
    seq, prev = [], None
    for r in st:
        if r['state'] != prev:
            seq.append(f"{r['t']}s:{r['state']}")
            prev = r['state']
    # 状态持续时间
    times = [fnum(r['t'], 0.0) for r in st]
    share = {}
    for i, r in enumerate(st):
        end = times[i + 1] if i + 1 < len(times) else dur
        share[r['state']] = share.get(r['state'], 0.0) + max(0.0, end - times[i])

    # GNSS：原始相邻位移（含跨 bag 缺口，单独标注）
    deltas, gaps = [], []
    for a, b in zip(gn, gn[1:]):
        de = fnum(b['de'], 0.0) - fnum(a['de'], 0.0)
        dn = fnum(b['dn'], 0.0) - fnum(a['dn'], 0.0)
        deltas.append(math.hypot(de, dn))
        gaps.append(fnum(b['t'], 0.0) - fnum(a['t'], 0.0))
    gstate = Counter(r['gnss_state'] for r in od)
    last_od = od[-1] if od else {}
    # 里程计路径长度
    path = 0.0
    for a, b in zip(om, om[1:]):
        path += math.hypot(fnum(b['x'], 0) - fnum(a['x'], 0),
                           fnum(b['y'], 0) - fnum(a['y'], 0))

    def pct(vals, p):
        if not vals:
            return None
        s = sorted(vals)
        return s[min(len(s) - 1, int(len(s) * p))]

    return {
        'bag': tag,
        'duration_s': round(dur, 1),
        'state_share_s': {k: round(v, 1) for k, v in share.items()},
        'state_sequence': seq[:20],
        'dist_first_m': fnum(st[0]['dist']) if st else None,
        'dist_last_m': fnum(st[-1]['dist']) if st else None,
        'dist_min_m': min((fnum(r['dist']) for r in st if fnum(r['dist']) is not None),
                          default=None),
        'valid_cells_median': pct([fnum(r['valid_cells']) for r in st
                                   if fnum(r['valid_cells']) is not None], 0.5),
        'candidates_median': pct([fnum(r['cand_n']) for r in st
                                  if fnum(r['cand_n']) is not None], 0.5),
        'gnss_delta_median_m': round(pct(deltas, 0.5), 3) if deltas else None,
        'gnss_delta_max_m': round(max(deltas), 3) if deltas else None,
        'gnss_gap_max_s': round(max(gaps), 1) if gaps else None,
        'gnss_state_share': dict(gstate),
        'gate_last': {k: last_od.get(k) for k in
                      ('gnss_state', 'sats', 'hdop', 'used', 'rejected', 'jumps',
                       'innov', 'reanchors', 'aligned', 'offset_deg')} if last_od else {},
        'motion_blocked_frames': sum(1 for r in od if r.get('blocked') == 'True'),
        'odom_frames': len(od),
        'odom_path_m': round(path, 2),
        'ssmap_cells_first': fnum(ss[0]['cells']) if ss else None,
        'ssmap_cells_last': fnum(ss[-1]['cells']) if ss else None,
        'map_cleared_events': [{'t': r['t'], 'data': r['data']} for r in ev],
    }


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    csv_dir = sys.argv[1]
    prefix = sys.argv[2] if len(sys.argv) > 2 else os.path.join(csv_dir, '')
    tags = sorted({os.path.basename(p).rsplit('_status.csv', 1)[0]
                   for p in glob.glob(os.path.join(csv_dir, 'a3d_*_status.csv'))
                   if not p.endswith('_odom_status.csv')})
    out = [bag_summary(csv_dir, t) for t in tags]
    with open(f'{prefix}summary.json', 'w') as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)

    lines = ['# 每个 bag 的摘要（自动生成）', '',
             '| bag | 时长 | 状态占比 | dist 起→末 | valid_cells | cand | '
             'GNSS 原始跳变 中位/最大 | 记录缺口 | 门控末态 used/rej/jumps | 里程计路径 | 地图 cell |',
             '|---|---:|---|---:|---:|---:|---|---:|---|---:|---:|']
    for r in out:
        share = ' '.join(f'{k}={v:.0f}s' for k, v in
                         sorted((r['state_share_s'] or {}).items(),
                                key=lambda kv: -kv[1]))
        gate = r['gate_last']
        lines.append(
            f"| {r['bag']} | {r['duration_s']}s | {share} | "
            f"{r['dist_first_m']}→{r['dist_last_m']} | "
            f"{r['valid_cells_median']} | {r['candidates_median']}/24 | "
            f"{r['gnss_delta_median_m']}/{r['gnss_delta_max_m']} m | "
            f"{r['gnss_gap_max_s']}s | "
            f"{gate.get('used')}/{gate.get('rejected')}/{gate.get('jumps')} "
            f"({gate.get('gnss_state')}) | {r['odom_path_m']} m | "
            f"{r['ssmap_cells_first']}→{r['ssmap_cells_last']} |")
    with open(f'{prefix}summary.md', 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    # ---- 跨 bag 的 GNSS 连续性（换场地/搬车会造成一次大跳变）----
    seq = []
    for meta in sorted(glob.glob(os.path.join(csv_dir, 'a3d_*_meta.json'))):
        m = json.load(open(meta))
        tag = m['bag']
        for r in read_csv(os.path.join(csv_dir, f'{tag}_gnss.csv')):
            seq.append((m['t_start_unix'] + fnum(r['t'], 0.0),
                        fnum(r['lat'], 0.0), fnum(r['lon'], 0.0)))
    seq.sort()
    # 用整段记录的第一次定位当原点，重算绝对 ENU（每个 bag 的 CSV 是各自原点的）
    lat0, lon0 = seq[0][1], seq[0][2] if seq else (0.0, 0.0)
    lat0, lon0 = seq[0][1], seq[0][2]
    enu = []
    for t, lat, lon in seq:
        dn = (lat - lat0) * math.pi / 180 * 6378137.0
        de = ((lon - lon0) * math.pi / 180 * 6378137.0
              * math.cos(lat0 * math.pi / 180))
        enu.append((t, de, dn))
    seq = enu
    cross = []
    for a, b in zip(seq, seq[1:]):
        dt = b[0] - a[0]
        d = math.hypot(b[1] - a[1], b[2] - a[2])
        if dt > 5.0 or d > 2.0:
            cross.append({'gap_s': round(dt, 1), 'jump_m': round(d, 2),
                          'from_t': round(a[0], 1), 'to_t': round(b[0], 1)})
    lines += ['', '## 跨 bag 的 GNSS 连续性（>5 s 缺口 或 >2 m 单步跳变）', '',
              '这一段的记录里有多次换场地/搬车，跳变与缺口是那条链路的触发点。', '']
    if cross:
        lines.append('| 缺口 | 单步位移 |')
        lines.append('|---:|---:|')
        for c in cross:
            lines.append(f"| {c['gap_s']} s | {c['jump_m']} m |")
    else:
        lines.append('（没有 >5 s 缺口或 >2 m 跳变）')
    with open(f'{prefix}summary.md', 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    json.dump(cross, open(f'{prefix}gnss_cross_bag.json', 'w'), indent=1)
    print(f'  跨 bag 跳变/缺口: {len(cross)} 处')
    print(f'… 共 {len(out)} 个 bag → {prefix}summary.json / summary.md')
    return 0


if __name__ == '__main__':
    sys.exit(main())
