import sys, math, sqlite3, bisect, json
import numpy as np
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from a3d_nav import a3d_core as core

def c2xyz(m):
    off={f.name:f.offset for f in m.fields}; n=m.width*m.height
    buf=np.frombuffer(bytes(m.data),dtype=np.uint8); out=np.empty((n,3),np.float32)
    for i,ax in enumerate(('x','y','z')):
        out[:,i]=np.ndarray((n,),dtype='<f4',buffer=buf,offset=off[ax],strides=(m.point_step,))
    return out

db=sys.argv[1]
con=sqlite3.connect(f'file:{db}?mode=ro',uri=True)
names={t:n for t,n in con.execute('select id,name from topics')}
def tid(t): return [k for k,n in names.items() if n==t][0]
ss=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/ssmap")} order by timestamp').fetchall()
stat=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/status")} order by timestamp').fetchall()
con.close()
stmap={}
for ts,d in stat:
    try: stmap[ts]=json.loads(ser.deserialize_message(bytes(d),String).data)
    except Exception: pass
stts=sorted(stmap)
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi

p=core.A3DParams(dbscan_enabled=True)
frames=[]
for k in range(0,len(ss),max(1,len(ss)//60)):
    ts,data=ss[k]
    j=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[j]]
    x=float(d.get('x') or 0);y=float(d.get('y') or 0);yaw=float(d.get('yaw') or 0)
    bearing=wrap(math.atan2(float(d['goal'][1])-y,float(d['goal'][0])-x)-yaw)
    Q=c2xyz(ser.deserialize_message(bytes(data),PointCloud2)); Q=Q[np.isfinite(Q).all(axis=1)]
    dxy=Q[:,:2]-np.array([x,y]);c,s_=math.cos(yaw),math.sin(yaw)
    Qr=np.stack([c*dxy[:,0]+s_*dxy[:,1],-s_*dxy[:,0]+c*dxy[:,1],Q[:,2]],axis=1)
    rq=np.hypot(Qr[:,0],Qr[:,1]); Qr=Qr[(rq>=0.5)&(rq<=12.0)]
    key=np.rint(Qr/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); Qr=Qr[np.sort(idx)]
    frames.append((Qr,bearing))
print(f'帧数 {len(frames)}\n')

def plan(h, flat, n_u, bearing, p, align_pow=2, lam_mode='sigmoid', lam_max=None, env=None):
    N=p.n_sectors
    lam=core.steering_weights(N,core.sector_index(bearing,N),lam_mode,
                              p.lambda_min, lam_max if lam_max else p.lambda_max,
                              p.sigmoid_k,p.sigmoid_center_frac)
    align=np.maximum(0.0,np.cos(np.arange(N)*p.sector_angle-bearing))**align_pow
    f=lam*h**align_pow*align          # h^align_pow 与 cos^align_pow 同步，便于对比"地形 vs 目标"权重
    cand=(flat>=p.flatness_threshold)&(n_u>=p.min_path_cells)
    if env is not None:
        cand&=np.abs(wrap(np.arange(N)*p.sector_angle-bearing))<=env
    if not np.any(cand): return -1,0.0
    b=int(np.argmax(np.where(cand,f,-np.inf)))
    return b,float(np.clip(h[b],0,1))

# 先取出一批"目标扇区可用"的帧
usable=[]
for Qr,bearing in frames:
    r=core.evaluate(Qr,p,bearing)
    ig=core.sector_index(bearing,p.n_sectors)
    m=p.n_cells
    obs=r.counts>=p.min_points
    usu=obs&(np.arange(m)[None,:]<r.first_bad[:,None])
    n_u=usu.sum(axis=1)
    h=np.where(n_u>=1,(r.ti*usu).sum(axis=1)/np.maximum(n_u,1),0.0)
    cand=(r.flatness>=p.flatness_threshold)&(n_u>=p.min_path_cells)
    usable.append((h,r.flatness,n_u,bearing,ig,cand))

n_ig_ok=sum(1 for h,fl,nu,b,ig,c in usable if h[ig]>0.005)
n_cand_ig=sum(1 for h,fl,nu,b,ig,c in usable if c[ig])
print(f'目标扇区 h>0.005 的帧: {n_ig_ok}/{len(usable)} ({n_ig_ok/len(usable):.0%})')
print(f'目标扇区通过硬门控(可当候选)的帧: {n_cand_ig}/{len(usable)} ({n_cand_ig/len(usable):.0%})')
print()
sub=[u for u in usable if u[5][u[4]]]
print(f'--- 只取"目标扇区可作候选"的 {len(sub)} 帧，看规划器选不选它 ---')
variants=[
 ('当前: h^2·cos², λ sigmoid 0.2–2.0', dict(align_pow=2)),
 ('cos⁴ (更看目标)',                    dict(align_pow=4)),
 ('cos¹ (更看地形)',                    dict(align_pow=1)),
 ('λ_max=4.0',                        dict(align_pow=2, lam_max=4.0)),
 ('λ 平均分布 triangle',                dict(align_pow=2, lam_mode='triangle')),
 ('目标包络 ±0.6 rad',                  dict(align_pow=2, env=0.6)),
 ('目标包络 ±0.35 rad',                 dict(align_pow=2, env=0.35)),
]
for label,kw in variants:
    ok=0; dd=[]
    for h,fl,nu,b,ig,c in sub:
        bp,vr=plan(h,fl,nu,b,p,**kw)
        if bp<0: continue
        d=abs((bp-ig+12)%24-12); dd.append(d); ok+= (d<=1)
    print(f'  {label:34} best 落在目标±1扇区: {ok/len(sub):6.1%}   中位角距 {np.median(dd) if dd else -1:.0f} 扇区')
