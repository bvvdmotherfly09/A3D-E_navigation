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
lid=con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/lidar")} order by timestamp').fetchall()
ss=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/ssmap")} order by timestamp').fetchall()
stat=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/status")} order by timestamp').fetchall()
con.close()
stmap={}
for ts,d in stat:
    try: stmap[ts]=json.loads(ser.deserialize_message(bytes(d),String).data)
    except Exception: pass
stts=sorted(stmap)

def cell_spans(P):
    """按 A3D 的 24×5 走廊分格，返回各格 z 极差（只看点数>=6 的格）"""
    spans=[]
    n,m=24,5
    ang=np.arange(n)*2*math.pi/n
    ca,sa=np.cos(ang)[:,None],np.sin(ang)[:,None]
    lat=ca*P[None,:,1]-sa*P[None,:,0]; rad=ca*P[None,:,0]+sa*P[None,:,1]
    for i in range(n):
        ins=(np.abs(lat[i])<=0.285)&(rad[i]>=1.0)&(rad[i]<=6.0)
        if not ins.any(): continue
        rr,zz=rad[i][ins],P[ins,2]
        for k in range(m):
            sel=(rr>=1.0+k)&(rr<2.0+k)
            if sel.sum()<6: continue
            zk=zz[sel]
            med=np.median(zk); kk=zk[np.abs(zk-med)<=0.35]
            if len(kk)<6: continue
            spans.append(float(kk.max()-kk.min()))
    return np.array(spans)

print('=== 同一时刻：单帧原始点云 vs 融合 map 表面，每个 A3D 格的 z 极差 ===')
print(f'{"t":>8} {"raw格数":>7} {"raw中位":>8} {"raw>0.45":>9} | {"map格数":>7} {"map中位":>8} {"map>0.45":>9}')
r_med=[];r_bad=[];m_med=[];m_bad=[]
for k in range(0,len(ss),max(1,len(ss)//12)):
    ts,data=ss[k]
    j=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[j]]
    x=float(d.get('x') or 0);y=float(d.get('y') or 0);yaw=float(d.get('yaw') or 0)
    # 最近的原始帧
    i=min(bisect.bisect_left([t for t,_ in lid],ts),len(lid)-1)
    mraw=ser.deserialize_message(bytes(lid[i][1]),PointCloud2); P=c2xyz(mraw)
    P=P[np.isfinite(P).all(axis=1)]
    rr=np.hypot(P[:,0],P[:,1]); P=P[(rr>=0.5)&(rr<=12.0)]
    key=np.rint(P/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); P=P[np.sort(idx)]
    sr=cell_spans(P)
    mm=ser.deserialize_message(bytes(data),PointCloud2); Q=c2xyz(mm)
    Q=Q[np.isfinite(Q).all(axis=1)]
    dxy=Q[:,:2]-np.array([x,y]);c,s_=math.cos(yaw),math.sin(yaw)
    Qr=np.stack([c*dxy[:,0]+s_*dxy[:,1],-s_*dxy[:,0]+c*dxy[:,1],Q[:,2]],axis=1)
    rq=np.hypot(Qr[:,0],Qr[:,1]); Qr=Qr[(rq>=0.5)&(rq<=12.0)]
    key=np.rint(Qr/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); Qr=Qr[np.sort(idx)]
    sm=cell_spans(Qr)
    if len(sr)==0 or len(sm)==0: continue
    r_med.append(np.median(sr));r_bad.append(np.mean(sr>0.45));m_med.append(np.median(sm));m_bad.append(np.mean(sm>0.45))
    print(f'{ts/1e9%100000:8.1f} {len(sr):7d} {np.median(sr):8.3f} {np.mean(sr>0.45):9.0%} | '
          f'{len(sm):7d} {np.median(sm):8.3f} {np.mean(sm>0.45):9.0%}')
print()
print(f'原始单帧：z 极差中位 {np.mean(r_med):.3f} m，>0.45 m 的格 {np.mean(r_bad):.0%}')
print(f'融合 map：z 极差中位 {np.mean(m_med):.3f} m，>0.45 m 的格 {np.mean(m_bad):.0%}')
