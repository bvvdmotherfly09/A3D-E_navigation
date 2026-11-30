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
F=[]
for k in range(0,len(ss),max(1,len(ss)//60)):
    ts,data=ss[k]
    j=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[j]]
    x=float(d.get('x') or 0);y=float(d.get('y') or 0);yaw=float(d.get('yaw') or 0)
    bearing=wrap(math.atan2(float(d['goal'][1])-y,float(d['goal'][0])-x)-yaw)
    Q=c2xyz(ser.deserialize_message(bytes(data),PointCloud2)); Q=Q[np.isfinite(Q).all(axis=1)]
    dxy=Q[:,:2]-np.array([x,y]);c,s_=math.cos(yaw),math.sin(yaw)
    Qr=np.stack([c*dxy[:,0]+s_*dxy[:,1],-s_*dxy[:,0]+c*dxy[:,1],Q[:,2]],axis=1)
    rq=np.hypot(Qr[:,0],Qr[:,1]); Qr=Qr[(rq>=0.5)&(rq<=12.0)]
    key=np.rint(Qr/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); F.append(Qr[np.sort(idx)])
def stats(over, env=None, unobs_neutral=None, hmin=2):
    q=core.A3DParams(dbscan_enabled=True, **over)
    dd=[];stop=0;tot=0
    for Qr in F:
        pass
    return None
# 直接逐帧算
def run(over, env=None, unobs=None, hmin=2):
    q=core.A3DParams(dbscan_enabled=True, **over)
    res=[]
    for Qr in F:
        # 需要 bearing：重算
        pass
    return res
# 简化：把 bearing 一起存下来
F2=[]
for k in range(0,len(ss),max(1,len(ss)//60)):
    ts,data=ss[k]
    j=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[j]]
    x=float(d.get('x') or 0);y=float(d.get('y') or 0);yaw=float(d.get('yaw') or 0)
    F2.append((F[len(F2)], wrap(math.atan2(float(d['goal'][1])-y,float(d['goal'][0])-x)-yaw)))
def evaluate_variant(q, env=None, unobs=None, hmin=2, align_pow=2):
    out=[]
    for Qr,bearing in F2:
        r=core.evaluate(Qr,q,bearing)
        m=q.n_cells
        obs=r.counts>=q.min_points
        usu=obs&(np.arange(m)[None,:]<r.first_bad[:,None])
        n_u=usu.sum(axis=1)
        h=np.where(n_u>=hmin,(r.ti*usu).sum(axis=1)/np.maximum(n_u,1),0.0)
        if unobs is not None:
            h=np.where((n_u==0)&(r.first_bad==m), unobs, h)   # 完全未观测但也没被挡
        cand=(r.flatness>=q.flatness_threshold)&(n_u>=max(1,hmin-1))
        if unobs is not None:
            cand=cand|((n_u==0)&(r.first_bad==m))
        lam=core.steering_weights(q.n_sectors,core.sector_index(bearing,q.n_sectors),q.steering_mode,
                                  q.lambda_min,q.lambda_max,q.sigmoid_k,q.sigmoid_center_frac)
        align=np.maximum(0.0,np.cos(np.arange(q.n_sectors)*q.sector_angle-bearing))**align_pow
        f=lam*h**align_pow*align
        if env is not None:
            cand=cand&(np.abs(wrap(np.arange(q.n_sectors)*q.sector_angle-bearing))<=env)
        if not np.any(cand): out.append(('stop',0.0)); continue
        b=int(np.argmax(np.where(cand,f,-np.inf)))
        ig=core.sector_index(bearing,q.n_sectors)
        out.append(('go',abs((b-ig+12)%24-12)))
    return out
print(f'帧数 {len(F2)}\n')
for label,kw in [
  ('当前部署（h 需 n_usable>=2, 无包络）', dict(hmin=2)),
  ('h 需 >=1',                        dict(hmin=1)),
  ('h 需 >=1 + 目标包络 ±0.6 rad',      dict(hmin=1, env=0.6)),
  ('h 需 >=1 + 未观测(未阻挡)记 0.3',    dict(hmin=1, unobs=0.3)),
  ('h 需 >=1 + 未观测 0.3 + 包络 ±0.6', dict(hmin=1, unobs=0.3, env=0.6)),
]:
    o=evaluate_variant(p, **kw)
    go=[d for s,d in o if s=='go']; stop=sum(1 for s,_ in o if s=='stop')
    print(f'  {label:34} 停车 {stop/len(o):5.1%}  | 行驶帧里 best 距目标≤1扇区 '
          f'{np.mean([d<=1 for d in go]) if go else 0:5.1%}  中位角距 {np.median(go) if go else -1:.0f}')
