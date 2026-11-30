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
    key=np.rint(Qr/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); F.append((Qr[np.sort(idx)],bearing))

p=core.A3DParams(dbscan_enabled=True)
def run(hmin, neutral=None, hpow=2, lam_min=None, lam_max=None):
    ok=0; nogo=[0,0,0]; tot=0
    for Qr,bearing in F:
        r=core.evaluate(Qr,p,bearing)
        m=p.n_cells
        obs=r.counts>=p.min_points
        usu=obs&(np.arange(m)[None,:]<r.first_bad[:,None])
        n_u=usu.sum(axis=1)
        h=np.where(n_u>=hmin,(r.ti*usu).sum(axis=1)/np.maximum(n_u,1),0.0)
        cand=(r.flatness>=p.flatness_threshold)&(n_u>=hmin)
        if neutral is not None:
            # "未观测、也没被截断"= 不知道，但不是确认阻挡 → 给中性权重
            unknown=(n_u==0)&(r.first_bad==m)
            h=np.where(unknown, neutral, h)
            cand=cand|unknown
        lam=core.steering_weights(p.n_sectors,core.sector_index(bearing,p.n_sectors),p.steering_mode,
                                  lam_min or p.lambda_min, lam_max or p.lambda_max,
                                  p.sigmoid_k,p.sigmoid_center_frac)
        align=np.maximum(0.0,np.cos(np.arange(p.n_sectors)*p.sector_angle-bearing))**hpow
        f=lam*h**hpow*align
        tot+=1
        if not np.any(cand):
            nogo[0]+=1; continue
        b=int(np.argmax(np.where(cand,f,-np.inf)))
        ig=core.sector_index(bearing,p.n_sectors)
        dd=abs((b-ig+12)%24-12)
        if dd<=1: ok+=1
        nogo[1 if dd<=3 else 2]+=1
    return tot, nogo[0], ok
print(f'{"方案":46} {"停车/无路":>9} {"选目标±1扇区":>12} {"选目标±3扇区内":>14}')
rows=[('部署值 (h 需 n_usable>=2)', 2, None),('h 需 >=1', 1, None)]
for nv in (0.15,0.25,0.35,0.45,0.55):
    rows.append((f'h>=1 + 未观测(未阻挡)记 {nv}', 1, nv))
for hmin,neutral in []: pass
for label,hmin,neutral in rows:
    tot,stop,ok=run(hmin,neutral)
    print(f'{label:46} {stop/tot:9.1%} {ok/tot:12.1%} {(ok+0)/tot:14.1%}')
# 更细：±3 扇区
print()
print('（“不停车”约束下，任何方案停车率都应为 0%；下面单看目标贴近度）')
def run2(hmin, neutral=None, hpow=2, lam_max=None):
    ok=0; mid=0; far=0; stop=0; tot=0
    for Qr,bearing in F:
        r=core.evaluate(Qr,p,bearing)
        m=p.n_cells
        obs=r.counts>=p.min_points
        usu=obs&(np.arange(m)[None,:]<r.first_bad[:,None])
        n_u=usu.sum(axis=1)
        h=np.where(n_u>=hmin,(r.ti*usu).sum(axis=1)/np.maximum(n_u,1),0.0)
        cand=(r.flatness>=p.flatness_threshold)&(n_u>=hmin)
        if neutral is not None:
            unknown=(n_u==0)&(r.first_bad==m)
            h=np.where(unknown, neutral, h); cand=cand|unknown
        lam=core.steering_weights(p.n_sectors,core.sector_index(bearing,p.n_sectors),p.steering_mode,
                                  p.lambda_min, lam_max or p.lambda_max, p.sigmoid_k, p.sigmoid_center_frac)
        align=np.maximum(0.0,np.cos(np.arange(p.n_sectors)*p.sector_angle-bearing))**hpow
        f=lam*h**hpow*align
        tot+=1
        if not np.any(cand): stop+=1; continue
        b=int(np.argmax(np.where(cand,f,-np.inf)))
        ig=core.sector_index(bearing,p.n_sectors); dd=abs((b-ig+12)%24-12)
        if dd<=1: ok+=1
        elif dd<=3: mid+=1
        else: far+=1
    return tot,stop,ok,mid,far
for label,kw in [
  ('部署值', dict(hmin=2)),
  ('h>=1', dict(hmin=1)),
  ('h>=1 + λ_max=4', dict(hmin=1, lam_max=4.0)),
  ('h>=1 + cos^1', dict(hmin=1, hpow=1)),
  ('h>=1 + 未观测0.35', dict(hmin=1, neutral=0.35)),
  ('h>=1 + 未观测0.5', dict(hmin=1, neutral=0.5)),
]:
    tot,stop,ok,mid,far=run2(**kw)
    print(f'  {label:22} 停车 {stop/tot:5.1%} | ≤±1扇区 {ok/tot:5.1%} | ±2~3 {mid/tot:5.1%} | ≥±4 {far/tot:5.1%}')
