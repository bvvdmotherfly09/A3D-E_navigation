#!/usr/bin/env python3
"""用一个 bag 记录的 GNSS 观测，对比「旧门控（对上次接受的 fix 判跳变）」
与「新门控（新息 + 重锚）」的行为 —— 复现 2026-11-29 的永久锁死。

用法::

    python3 replay_gate.py <csv_dir> [--module <path to a3d_nav>] [--out <json>]

默认从 ``../../../src/a3d_nav`` 导入 `a3d_nav.odom_gate`。

注意：离线没有真实推算位姿，这里用「被接受的 fix 按 15% 拉回」近似上一版
`a3d_odom` 的行为；这只用于演示「旧实现会被一次大位移锁死、新实现能重锚」，
不是精度评估。
"""
import argparse
import glob
import json
import math
import os
import sys


def read_csv(path):
    with open(path) as fh:
        head = fh.readline().strip().split(',')
        return [dict(zip(head, p)) for p in
                (ln.rstrip('\n').split(',') for ln in fh) if len(p) == len(head)]


def fnum(v, d=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def collect(csv_dir):
    seq = []
    for meta_p in sorted(glob.glob(os.path.join(csv_dir, 'a3d_*_meta.json'))):
        m = json.load(open(meta_p))
        for r in read_csv(os.path.join(csv_dir, f"{m['bag']}_gnss.csv")):
            seq.append({'t': m['t_start_unix'] + fnum(r['t']),
                        'lat': fnum(r['lat']), 'lon': fnum(r['lon']),
                        'sats': int(fnum(r['sats'])), 'hdop': fnum(r['hdop'], None)
                        if r.get('hdop') not in (None, '') else None})
    seq.sort(key=lambda r: r['t'])
    if not seq:
        return []
    lat0, lon0 = seq[0]['lat'], seq[0]['lon']
    for r in seq:
        r['dn'] = (r['lat'] - lat0) * math.pi / 180 * 6378137.0
        r['de'] = ((r['lon'] - lon0) * math.pi / 180 * 6378137.0
                   * math.cos(lat0 * math.pi / 180))
    return seq


def run(seq, gate_mod, relocalize_after, use_predicted):
    GateConfig, GnssGate, FrameAligner = (gate_mod.GateConfig,
                                          gate_mod.GnssGate,
                                          gate_mod.FrameAligner)
    gate = GnssGate(GateConfig(relocalize_after=relocalize_after))
    aligner = FrameAligner(align_dist=1.0)
    pose = [0.0, 0.0]
    t0 = seq[0]['t']
    relocalized = 0
    trace = []
    for r in seq:
        now = r['t'] - t0
        xy = (r['de'], r['dn'])
        pred = None
        if use_predicted and aligner.offset is not None:
            c, s = math.cos(aligner.offset), math.sin(aligner.offset)
            pred = (aligner.origin[0] + c * pose[0] - s * pose[1],
                    aligner.origin[1] + s * pose[0] + c * pose[1])
        res = gate.check(xy, sats=r['sats'], hdop=r['hdop'], fix_ok=True,
                         now=now, predicted=pred)
        trace.append({'t': round(now, 2), 'accepted': bool(res.accepted),
                      'reason': res.reason, 'state': res.state,
                      'innov': None if res.innov != res.innov else round(res.innov, 2)})
        if res.accepted:
            aligner.update(xy, 0.0)
            tgt = aligner.to_odom(xy)
            if tgt is not None:
                if res.relocalized:
                    relocalized += 1
                    pose = [tgt[0], tgt[1]]
                else:
                    pose[0] += (tgt[0] - pose[0]) * 0.15
                    pose[1] += (tgt[1] - pose[1]) * 0.15
    return {'used': gate.n_used, 'rejected': gate.n_rejected,
            'jumps': gate.n_jump, 'relocalized': relocalized,
            'final_state': gate.state, 'trace': trace}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv_dir')
    ap.add_argument('--module', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        '..', '..', '..', 'src', 'a3d_nav'))
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    sys.path.insert(0, os.path.abspath(args.module))
    from a3d_nav import odom_gate  # noqa: E402

    seq = collect(args.csv_dir)
    if not seq:
        print('没有找到 GNSS CSV'); return 1
    print(f'共 {len(seq)} 帧 GNSS，跨度 {(seq[-1]["t"]-seq[0]["t"])/60:.1f} 分钟')
    old = run(seq, odom_gate, relocalize_after=0, use_predicted=False)
    new = run(seq, odom_gate, relocalize_after=10, use_predicted=True)
    print(f'{"行为":34s} {"used":>5s} {"rejected":>9s} {"jumps":>6s} '
          f'{"重锚":>4s}  末状态')
    for name, r in (('旧：对上次接受的 fix 判跳变', old),
                    ('新：新息 + 重锚（relocalize=10）', new)):
        print(f'{name:34s} {r["used"]:5d} {r["rejected"]:9d} {r["jumps"]:6d} '
              f'{r["relocalized"]:4d}  {r["final_state"]}')
    if args.out:
        with open(args.out, 'w') as fh:
            json.dump({'old': {k: v for k, v in old.items() if k != 'trace'},
                       'new': {k: v for k, v in new.items() if k != 'trace'},
                       'frames': len(seq)}, fh, indent=1, ensure_ascii=False)
        print(f'→ {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
