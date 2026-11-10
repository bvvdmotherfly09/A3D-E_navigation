#!/usr/bin/env python3
import pickle
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data' / 'concave_26'
FIG = HERE / 'figures'

for algo in ('a3d', 'a3de'):
    p = DATA / 'debug' / algo / 'snapshot_01.pkl'
    d = pickle.load(open(p, 'rb'))
    ti = np.asarray(d['ti']); lam = np.asarray(d['lam']); att = lam[:, None] * ti
    ap = np.degrees(np.asarray(d['angles'])); m = ti.shape[1]
    r0 = float(d['params']['a3d']['r_min']); cs = float(d['params']['a3d']['cell_size'])
    fig, ax = plt.subplots(figsize=(7.2, 9), constrained_layout=True)
    im = ax.imshow(att, origin='lower', aspect='auto', cmap='viridis', vmin=0, vmax=2)
    ax.set_xticks(range(m)); ax.set_xticklabels([f'{r0+(k+.5)*cs:.1f}' for k in range(m)])
    step = max(1, len(ap)//12)
    ax.set_yticks(range(0,len(ap),step)); ax.set_yticklabels([f'{i} ({ap[i]:.0f}°)' for i in range(0,len(ap),step)])
    ax.set_xlabel('radial cell centre [m]'); ax.set_ylabel('sector (angle)')
    ax.set_title(f'Cell attraction λ·TI — concave_26 / {algo}\nλgoal={lam[int(d["i_goal"])]:.2f}, h mean={np.mean(d["h"]):.2f}', fontsize=9)
    fig.colorbar(im, ax=ax, shrink=.8, label='λ·TI')
    fig.savefig(FIG / f'cell_concave_26_{algo}.png', dpi=170, bbox_inches='tight'); plt.close(fig)

    scan = np.asarray(d['scan']); cloud = np.asarray(d['cloud'])
    fig = plt.figure(figsize=(12,5), constrained_layout=True)
    for k,(pts,title) in enumerate([(scan,'single lidar frame'),(cloud,'fused local map (SLAM)')]):
        ax = fig.add_subplot(1,2,k+1, projection='3d')
        idx = np.linspace(0,len(pts)-1,min(4500,len(pts))).astype(int)
        q = pts[idx]
        sc = ax.scatter(q[:,0],q[:,1],q[:,2],c=q[:,2],s=2,cmap='viridis',linewidths=0)
        ax.scatter([0],[0],[0],c='red',s=30,marker='^')
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
        ax.set_title(f'{title}\n{len(pts)} points', fontsize=9)
        ax.view_init(elev=28, azim=-58); ax.set_box_aspect((1,1,.35))
    cb = fig.colorbar(sc, ax=fig.axes, shrink=.65); cb.set_label('z [m]')
    fig.suptitle(f'Local SLAM point cloud at mid-run — concave_26 / {algo}', fontsize=11)
    fig.savefig(FIG / f'slam_concave_26_{algo}.png', dpi=170, bbox_inches='tight'); plt.close(fig)
