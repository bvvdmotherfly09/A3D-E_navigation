#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build D1 pairs: 4 from T-24 final + 1 extra per world (maze/Rubicon)."""
import json, math, os, random
import numpy as np
from scipy.ndimage import distance_transform_edt
from collections import deque

BASE = '/mnt/d/Dev/Projects/A3D-E/_cache'
RES = 0.10; LIM = 14.0; SQ2 = math.sqrt(2)

def bfs(blocked, s):
    H, W = blocked.shape
    dist = np.full((H, W), np.inf); dist[s] = 0.0
    dq = deque([s]); nei = ((1,0,1),(-1,0,1),(0,1,1),(0,-1,1),(1,1,SQ2),(1,-1,SQ2),(-1,1,SQ2),(-1,-1,SQ2))
    while dq:
        y, x = dq.popleft(); d0 = dist[y, x]
        for dy, dx, w in nei:
            ny, nx = y+dy, x+dx
            if 0 <= ny < H and 0 <= nx < W and not blocked[ny, nx] and d0+w < dist[ny, nx]-1e-9:
                dist[ny, nx] = d0+w; dq.append((ny, nx))
    return dist

def maze_extra(existing, name='maze.sdf'):
    occ = np.load(os.path.expanduser(f'~/.cache/occ_{name}.npy'))
    def dil(rc):
        H, W = occ.shape; out = np.zeros_like(occ); pad = int(math.ceil(rc))
        for dy in range(-pad, pad+1):
            for dx in range(-pad, pad+1):
                if dx*dx+dy*dy > rc*rc: continue
                y0, y1 = max(0,-dy), min(H,H-dy); x0, x1 = max(0,-dx), min(W,W-dx)
                out[y0:y1,x0:x1] |= occ[y0+dy:y1+dy, x0+dx:x1+dx]
        return out
    blocked = dil(0.45/RES); start_ok = ~dil(0.75/RES)
    free = ~blocked
    ys, xs = np.where(start_ok); xm = -LIM+(xs+0.5)*RES; ym = -LIM+(ys+0.5)*RES
    keep = (np.abs(xm) <= 8.9) & (np.abs(ym) <= 8.9)
    starts = list(zip(ys[keep].tolist(), xs[keep].tolist()))
    rng = random.Random(7); rng.shuffle(starts)
    ys2, xs2 = np.where(free); xm2 = -LIM+(xs2+0.5)*RES; ym2 = -LIM+(ys2+0.5)*RES
    keep2 = (np.abs(xm2) <= 9.2) & (np.abs(ym2) <= 9.2)
    goals = list(zip(ys2[keep2].tolist(), xs2[keep2].tolist())); rng.shuffle(goals)
    goals = goals[::max(1, len(goals)//500)]
    def c2m(iy, ix): return round(-LIM+(ix+0.5)*RES, 2), round(-LIM+(iy+0.5)*RES, 2)
    for s in starts[:80]:
        d = bfs(blocked, s)
        for g in goals:
            pl = d[g]
            if not np.isfinite(pl): continue
            plm = float(pl)*RES
            if not (8.0 <= plm <= 20.0): continue
            sx, sy = c2m(*s); gx, gy = c2m(*g)
            e = math.hypot(gx-sx, gy-sy)
            if e < 6.0 or e > 18.0: continue
            if plm/e < 1.05: continue
            if all(math.hypot(sx-p['start'][0], sy-p['start'][1]) > 2.0 and
                   math.hypot(gx-p['goal'][0], gy-p['goal'][1]) > 2.0 for p in existing):
                return {'start':[sx,sy],'goal':[gx,gy],'euclid':round(e,2),'path_len':round(plm,2)}
    return None

def main():
    final = json.load(open(os.path.join(BASE, 't24_pairs_final.json')))
    out = {}
    for w in ['maze.sdf', 'rubicon.sdf']:
        pairs = final['worlds'][w]['pairs'][:4]
        if w == 'maze.sdf':
            extra = maze_extra(pairs, 'maze.sdf')
        else:
            # Rubicon: use P7 from the 8 candidate list (stable in teleport validation)
            rub = json.load(open(os.path.join(BASE, 'rubicon_terrain.json')))
            extra = rub['pairs'][6]
        pairs = pairs + [extra]
        out[w] = {'pairs': pairs}
        print(w, 'pairs', len(pairs), 'extra', extra)
    with open(os.path.join(BASE, 'd1_pairs.json'), 'w') as f:
        json.dump(out, f, indent=2)
    print('saved d1_pairs.json')

if __name__ == '__main__':
    main()
