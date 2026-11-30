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
rows=[]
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
    r=core.evaluate(Qr,p,bearing)
    ig=core.sector_index(bearing,p.n_sectors)
    if r.best_path<0: continue
    dd=abs((r.best_path-ig+12)%24-12)          # 环向扇区距离
    rows.append((dd, float(r.h[ig]), float(r.h.max()), float(r.h[r.best_path]),
                 float(r.attraction[ig]), float(r.attraction.max()),
                 float(r.v_ratio), ig, r.best_path))
rows=np.array([r[:7] for r in rows])
print(f'样本 {len(rows)} 帧')
print()
print('=== best_path 与目标扇区 i_goal 的角距（扇区数，1 扇区 = 15°）===')
dd=rows[:,0]
for lo,hi in [(0,0),(1,1),(2,3),(4,6),(7,99)]:
    m=(dd>=lo)&(dd<=hi)
    print(f'  {lo:2d}-{hi if hi<99 else "∞":>2} 扇区 ({lo*15:3d}°-{min(hi,12)*15:3d}°): {m.sum():5d} 帧  {m.mean():6.1%}')
print(f'  中位角距 {np.median(dd):.0f} 扇区 = {np.median(dd)*15:.0f}°，均值 {dd.mean():.1f} 扇区')
print()
print('=== h（自由空间系数）在目标扇区 vs 全场最大 ===')
print(f'  h[i_goal]:  中位 {np.median(rows[:,1]):.3f}  =0 的帧 {np.mean(rows[:,1]<=0.005):.0%}  =0.005~ 的帧 {np.mean((rows[:,1]>0.005)&(rows[:,1]<0.1)):.0%}')
print(f'  h.max():    中位 {np.median(rows[:,2]):.3f}')
print(f'  h[best]:    中位 {np.median(rows[:,3]):.3f}  <0.05 的帧 {np.mean(rows[:,3]<0.05):.0%}')
print()
print('=== 吸引力 f = λ·h²·cos²Δβ ===')
print(f'  f[i_goal]:  中位 {np.median(rows[:,4]):.4f}')
print(f'  f.max():    中位 {np.median(rows[:,5]):.4f}')
print(f'  f[i_goal] 占 f.max 的比例: 中位 {np.median(rows[:,4]/np.maximum(rows[:,5],1e-9)):.1%}')
print()
print('=== 若把 λ 与 cos² 都设成 1（只看地形，完全无目标偏好）：f 会怎么变 ===')
print('  → 上面的"目标扇区占最大吸引力比例"就是目标偏好在总决策里的权重')
print()
print(f'=== v_ratio(=h[best]) 中位 {np.median(rows[:,6]):.3f}；v_min=0.18, v_max=0.28 → h<0.64 时速度全被钳到 0.18 ===')
print(f'  h[best] < 0.64 的帧: {np.mean(rows[:,6]<0.64):.0%}')
