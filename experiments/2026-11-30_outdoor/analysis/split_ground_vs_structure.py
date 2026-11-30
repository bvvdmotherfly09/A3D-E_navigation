"""把 A3D 格的 z 极差拆成"地面带" vs "含结构"两部分。"""
import sys, math, json
import numpy as np
sys.path.insert(0,'/home/cat/work_space_A3DE/A3D-E_navigation/src/a3d_nav')
import os as _os
sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
from measure_ground_noise import load, ground_datum

N,M,RMIN,RMAX,CELL=24,5,1.0,6.0,1.0
def spans(P, pose, min_pts=6):
    if len(P)<50: return np.zeros(0)
    c,s=math.cos(pose[3]),math.sin(pose[3])
    dx,dy=P[:,0]-pose[0],P[:,1]-pose[1]
    L=np.stack([c*dx+s*dy,-s*dx+c*dy,P[:,2]-pose[2]],axis=1)
    ang=np.arange(N)*2*math.pi/N
    ca,sa=np.cos(ang)[:,None],np.sin(ang)[:,None]
    lat=ca*L[None,:,1]-sa*L[None,:,0]; rad=ca*L[None,:,0]+sa*L[None,:,1]
    out=[]
    for i in range(N):
        ins=(np.abs(lat[i])<=0.285)&(rad[i]>=RMIN)&(rad[i]<=RMAX)
        if not ins.any(): continue
        rr,zz=rad[i][ins],L[ins,2]
        for k in range(M):
            sel=(rr>=RMIN+k*CELL)&(rr<RMIN+(k+1)*CELL)
            if sel.sum()<min_pts: continue
            zk=zz[sel]; md=np.median(zk); kk=zk[np.abs(zk-md)<=0.35]
            if len(kk)<min_pts: continue
            out.append(float(kk.max()-kk.min()))
    return np.array(out)

def stmap(S,t):
    if not S: return np.zeros(4)
    ts=np.array([s[0] for s in S]); k=int(np.clip(np.searchsorted(ts,t),0,len(S)-1)); d=S[k][1]
    return np.array([float(d.get('x') or 0),float(d.get('y') or 0),0.0,float(d.get('yaw') or 0)])

print(f'{"bag":26} {"全点 z极差":>11} {">0.45":>6} | {"地面带 z极差":>12} {">0.45":>6} | {"地面占比":>8}')
for db,name in [
  ('bags/a3d_20261130_122621/bag/bag_0.db3','旧 122621 M2关'),
  ('bags/a3d_20261130_122925/bag/bag_0.db3','旧 122925 M2关'),
  ('bags/a3d_20261130_144004/bag/bag_0.db3','新 144004 M2开'),
  ('bags/a3d_20261130_144117/bag/bag_0.db3','新 144117 M2开'),
  ('bags/a3d_20261130_144251/bag/bag_0.db3','新 144251 M2开'),
  ('bags/a3d_20261130_144427/bag/bag_0.db3','新 144427 M2开'),
  ('bags/a3d_20261130_144606/bag/bag_0.db3','新 144606 M2开'),
]:
    F,S=load(db)
    if not F: print(f'{name}: 空'); continue
    A=[];G=[];FR=[]
    for k in range(0,len(F),8):
        P=F[k][1]
        if len(P)<500: continue
        pose=stmap(S,F[k][0])
        sa=spans(P,pose)
        zg=ground_datum(P[:,2])
        Pb=P[np.abs(P[:,2]-zg)<=0.30]
        sg=spans(Pb,pose) if len(Pb)>200 else np.zeros(0)
        if len(sa)==0: continue
        A.append((np.median(sa),np.mean(sa>0.45)))
        if len(sg): G.append((np.median(sg),np.mean(sg>0.45)))
        FR.append(len(Pb)/len(P))
    A=np.array(A); 
    if len(G)==0: print(f'{name}: 地面带点太少'); continue
    G=np.array(G)
    print(f'{name:26} {np.median(A[:,0]):11.3f} {np.median(A[:,1]):6.0%} | '
          f'{np.median(G[:,0]):12.3f} {np.median(G[:,1]):6.0%} | {np.median(FR):8.0%}   (帧 {len(A)})')
