#!/usr/bin/env python3
"""data/csv → data/summary.json + data/summary.md（纯统计，不需要 ROS）。

    python3 summarize.py            # 读 ../data/csv，写 ../data/summary.*
"""
import collections
import csv
import glob
import json
import math
import os
import re
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(HERE)
CSVD = os.path.join(EXP, 'data', 'csv')
OUT = os.path.join(EXP, 'data')


def f(v, d=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def rd(bag, tag):
    p = os.path.join(CSVD, '%s_%s.csv' % (bag, tag))
    if not os.path.exists(p):
        return []
    return list(csv.DictReader(open(p)))


def segments(seq):
    out = []
    for i, s in enumerate(seq):
        if not out or out[-1][0] != s:
            out.append([s, i, i])
        else:
            out[-1][2] = i
    return out


def pct(v, q):
    v = sorted(v)
    if not v:
        return 0.0
    k = min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))
    return v[k]


def one(bag):
    st_rows = rd(bag, 'status')
    enu = rd(bag, 'enu')
    sp = rd(bag, 'setpoint')
    boss = rd(bag, 'boss')
    oss = rd(bag, 'odom_status')
    gs = rd(bag, 'gnss_status')
    gf = rd(bag, 'gnss')
    cs = rd(bag, 'cloud_stats')
    meta = {}
    mp = os.path.join(CSVD, bag + '_meta.json')
    if os.path.exists(mp):
        meta = json.load(open(mp))

    out = {'bag': bag, 'duration_s': round(f(meta.get('duration_s')), 2),
           'message_count': meta.get('message_count')}

    if st_rows:
        t = [f(r['t']) for r in st_rows]
        dist = [f(r['dist']) for r in st_rows]
        vr = [f(r['v_ratio']) for r in st_rows]
        states = [r['state'] for r in st_rows]
        goal = (f(st_rows[0]['goal_x'], float('nan')), f(st_rows[0]['goal_y'], float('nan')))
        st_dur = {}
        for s, i0, i1 in segments(states):
            st_dur[s] = round(st_dur.get(s, 0.0) + (t[i1] - t[i0]), 1)
        out['a3d_state'] = {
            'first': states[0], 'last': states[-1],
            'durations_s': dict(sorted(st_dur.items(), key=lambda kv: -kv[1])),
            'nav_share': round(st_dur.get('NAVIGATE', 0.0) / max(1e-9, t[-1] - t[0]), 3),
        }
        out['goal'] = {'x': goal[0], 'y': goal[1],
                       'received': bool(int(f(st_rows[0]['goal_received'], 0)))}
        out['dist_m'] = {'start': round(dist[0], 2), 'min': round(min(dist), 2),
                         'end': round(dist[-1], 2),
                         'closed': round(dist[0] - min(dist), 2)}
        out['v_ratio'] = {
            'mean': round(st.mean(vr), 3), 'p05': round(pct(vr, 0.05), 3),
            'min': round(min(vr), 3), 'max': round(max(vr), 3),
            'zero_frac': round(sum(1 for v in vr if v <= 1e-9) / len(vr), 4),
        }
        estop_t = [f(r['t']) - t[0] for r in st_rows if r['gate'] == 'estop']
        out['estop_gate'] = {'rows': len(estop_t),
                             'seconds': round(len(estop_t) * (t[-1] - t[0]) / len(t), 1),
                             'first_t': round(estop_t[0], 1) if estop_t else None}
        rc = [int(f(r['reset_count'], 0)) for r in st_rows]
        out['reset_count'] = {'first': rc[0], 'last': rc[-1]}
        out['escape_count_max'] = max(int(f(r['escape_count'], 0)) for r in st_rows)
        out['valid_cells'] = {'median': int(pct([f(r['valid_cells']) for r in st_rows], 0.5)),
                              'min': int(min(f(r['valid_cells']) for r in st_rows)),
                              'max': int(max(f(r['valid_cells']) for r in st_rows))}
        out['map_points'] = {'first': int(f(st_rows[0]['map_points'])),
                             'last': int(f(st_rows[-1]['map_points'])),
                             'max': int(max(f(r['map_points']) for r in st_rows))}
        out['fr1_hz'] = round(pct([f(r['fr1_hz']) for r in st_rows], 0.5), 2)
        out['pred_err_m'] = {'mean': round(st.mean([f(r['pred_err_m']) for r in st_rows]), 3),
                             'p95': round(pct([f(r['pred_err_m']) for r in st_rows], 0.95), 3)}
        cand = [int(f(r['n_cand'])) for r in st_rows]
        out['n_candidates'] = {'mean': round(st.mean(cand), 1), 'min': min(cand), 'max': max(cand)}
        # 地图（a3d 认为的）覆盖
        out['map_points'] = out['map_points']

    if enu:
        x = [f(r['x']) for r in enu]
        y = [f(r['y']) for r in enu]
        t = [f(r['t']) for r in enu]
        jumps = [math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]) for i in range(1, len(x))]
        # >0.5 m 的单帧位移不是车轮走出来的，是 ENU 修正/复位，计进里程会虚高
        path = sum(j for j in jumps if j <= 0.5)
        path_raw = sum(jumps)
        out['trajectory'] = {
            'start': [round(x[0], 2), round(y[0], 2)],
            'end': [round(x[-1], 2), round(y[-1], 2)],
            'path_len_m': round(path, 2),
            'path_len_raw_m': round(path_raw, 2),
            'net_disp_m': round(math.hypot(x[-1] - x[0], y[-1] - y[0]), 2),
            'duration_s': round(t[-1] - t[0], 1),
            'mean_speed_mps': round(path / max(1e-9, t[-1] - t[0]), 3),
            'enu_jumps_gt_0.5m': [round(t[i] - t[0], 2) for i, j in enumerate(jumps, start=1) if j > 0.5],
        }

    if sp:
        v = [f(r['v']) for r in sp]
        w = [abs(f(r['w'])) for r in sp]
        t = [f(r['t']) for r in sp]
        dt = st.median([t[i] - t[i - 1] for i in range(1, len(t))]) if len(t) > 2 else 0.1
        longest, cur = 0.0, 0.0
        stop_longest, stop_cur = 0.0, 0.0
        for vi, wi in zip(v, w):
            if vi <= 1e-6:
                cur += dt
                longest = max(longest, cur)
            else:
                cur = 0.0
            if vi <= 1e-6 and wi <= 1e-6:
                stop_cur += dt
                stop_longest = max(stop_longest, stop_cur)
            else:
                stop_cur = 0.0
        out['setpoint'] = {
            'v_mean': round(st.mean(v), 3), 'v_max': round(max(v), 3),
            'v_positive_frac': round(sum(1 for s in v if s > 1e-6) / len(v), 3),
            'w_abs_mean': round(st.mean(w), 3), 'w_abs_max': round(max(w), 3),
            'longest_zero_v_s': round(longest, 2),
            'longest_full_stop_s': round(stop_longest, 2),
        }

    if boss:
        modes = collections.Counter(r['mode'] for r in boss)
        total = sum(modes.values())
        reasons = collections.Counter(r['reason'] for r in boss if r['reason'])
        out['a3d_e'] = {
            'mode_share': {k: round(v / total, 3) for k, v in modes.most_common()},
            'escape_level_max': max(int(f(r['escape_level'], 0)) for r in boss),
            'escape_resets_max': max(int(f(r['escape_resets'], 0)) for r in boss),
            'top_reasons': [{'reason': k, 'rows': v} for k, v in reasons.most_common(5)],
        }

    if oss:
        src = collections.Counter(r['cmd_src'] for r in oss)
        out['odom_status'] = {
            'cmd_src': dict(src),
            'cmd_fallbacks_max': max(int(f(r['cmd_fallbacks'], 0)) for r in oss),
            'wheel_fresh_frac': round(sum(1 for r in oss if r['wheel_fresh'] == '1') / len(oss), 3),
            'motion_blocked_rows': sum(1 for r in oss if r['motion_blocked'] == '1'),
            'gnss_state': dict(collections.Counter(r['gnss_state'] for r in oss)),
        }

    if gs:
        fix = [int(f(r['fix'], -1)) for r in gs]
        sats = [int(f(r['sats'], 0)) for r in gs if r['sats'] not in ('', 'None')]
        hdop = [f(r['hdop']) for r in gs if r['hdop'] not in ('', 'None')]
        out['gnss'] = {
            'status_msgs': len(gs), 'fix_values': dict(collections.Counter(fix)),
            'sats_median': int(pct(sats, 0.5)) if sats else None,
            'sats_min': min(sats) if sats else None,
            'hdop_median': round(pct(hdop, 0.5), 2) if hdop else None,
            'fix_msgs': len(gf),
        }

    if cs:
        for tag in ('local_map', 'ssmap'):
            rs = [r for r in cs if r['topic'] == tag]
            if not rs:
                continue
            out.setdefault('cloud', {})[tag] = {
                'frames': len(rs),
                'points_first': int(rs[0]['n']), 'points_last': int(rs[-1]['n']),
                'points_max': max(int(r['n']) for r in rs),
                'bbox_x': [round(min(f(r['x0']) for r in rs), 1), round(max(f(r['x1']) for r in rs), 1)],
                'bbox_y': [round(min(f(r['y0']) for r in rs), 1), round(max(f(r['y1']) for r in rs), 1)],
                'z_p95_median': round(pct([f(r['z_p95']) for r in rs], 0.5), 2),
            }
    return out


def md(summary):
    L = ['# 自动汇总（`analysis/summarize.py` 生成，勿手改）', '']
    L.append('| 项 | ' + ' | '.join(s['bag'] for s in summary) + ' |')
    L.append('|---|' + '|'.join(['---'] * len(summary)) + '|')

    def row(label, fn):
        L.append('| %s | %s |' % (label, ' | '.join(fn(s) for s in summary)))

    row('时长 / s', lambda s: '%.1f' % s.get('duration_s', 0))
    row('消息数', lambda s: str(s.get('message_count') or '-'))
    row('目标 (ENU)', lambda s: '(%.2f, %.2f)' % (s['goal']['x'], s['goal']['y']) if 'goal' in s else '-')
    row('起点→终点', lambda s: '(%s,%s) → (%s,%s)' % (*s['trajectory']['start'], *s['trajectory']['end']))
    row('路径长度 / m（剔除跳变）', lambda s: '%.1f' % s['trajectory']['path_len_m'])
    row('ENU 单帧跳变 >0.5 m', lambda s: ', '.join('%.1fs' % t for t in s['trajectory']['enu_jumps_gt_0.5m']) or '无')
    row('净位移 / m', lambda s: '%.1f' % s['trajectory']['net_disp_m'])
    row('平均速度 / (m/s)', lambda s: '%.3f' % s['trajectory']['mean_speed_mps'])
    row('距目标 起→最小→末', lambda s: '%.1f → %.1f → %.1f m' % (
        s['dist_m']['start'], s['dist_m']['min'], s['dist_m']['end']))
    row('v_ratio 均值 / p05 / 最小', lambda s: '%.2f / %.2f / %.2f' % (
        s['v_ratio']['mean'], s['v_ratio']['p05'], s['v_ratio']['min']))
    row('v=0 帧占比', lambda s: '%.2f%%' % (100 * s['v_ratio']['zero_frac']))
    row('指令 v>0 占比', lambda s: '%.1f%%' % (100 * s['setpoint']['v_positive_frac']))
    row('最长 v=0 段（可原地转）/ s', lambda s: '%.1f' % s['setpoint']['longest_zero_v_s'])
    row('最长完全静止段 / s', lambda s: '%.1f' % s['setpoint']['longest_full_stop_s'])
    row('指令 v 均值/最大', lambda s: '%.3f / %.3f m/s' % (s['setpoint']['v_mean'], s['setpoint']['v_max']))
    row('状态时长占比', lambda s: ', '.join(
        '%s %.0f%%' % (k, 100 * v / max(1e-9, sum(s['a3d_state']['durations_s'].values())))
        for k, v in s['a3d_state']['durations_s'].items()))
    row('a3d_e 模式占比', lambda s: ', '.join('%s %.0f%%' % (k, 100 * v) for k, v in s['a3d_e']['mode_share'].items()))
    row('escape 次数最大', lambda s: str(s.get('escape_count_max')))
    row('estop 门控', lambda s: '%s 帧 ≈ %.1f s' % (s['estop_gate']['rows'], s['estop_gate']['seconds']))
    row('reset_count 起→末', lambda s: '%s → %s' % (s['reset_count']['first'], s['reset_count']['last']))
    row('有效单元 中位/最小', lambda s: '%d / %d' % (s['valid_cells']['median'], s['valid_cells']['min']))
    row('地图点数 首/末/峰', lambda s: '%d / %d / %d' % (
        s['map_points']['first'], s['map_points']['last'], s['map_points']['max']))
    row('GNSS sats 中位/最小', lambda s: '%s / %s' % (s.get('gnss', {}).get('sats_median'), s.get('gnss', {}).get('sats_min')))
    row('HDOP 中位', lambda s: str(s.get('gnss', {}).get('hdop_median')))
    row('localmap 帧/点数峰', lambda s: '%s / %s' % (
        s.get('cloud', {}).get('local_map', {}).get('frames'),
        s.get('cloud', {}).get('local_map', {}).get('points_max')))
    row('localmap 覆盖 x/y', lambda s: '%s / %s' % (
        s.get('cloud', {}).get('local_map', {}).get('bbox_x'),
        s.get('cloud', {}).get('local_map', {}).get('bbox_y')))
    return '\n'.join(L) + '\n'


def main():
    pat = re.compile(r'^(a3d_\d{8}_\d{6})_status\.csv$')
    bags = sorted(m.group(1) for m in (pat.match(os.path.basename(p))
                                       for p in glob.glob(os.path.join(CSVD, '*_status.csv'))) if m)
    if not bags:
        print('没有 CSV')
        return 1
    summary = [one(b) for b in bags]
    with open(os.path.join(OUT, 'summary.json'), 'w') as fh:
        json.dump(summary, fh, indent=1, ensure_ascii=False)
    with open(os.path.join(OUT, 'summary.md'), 'w') as fh:
        fh.write(md(summary))
    print(md(summary))
    print('→ data/summary.json, data/summary.md')
    return 0


if __name__ == '__main__':
    sys.exit(main())
