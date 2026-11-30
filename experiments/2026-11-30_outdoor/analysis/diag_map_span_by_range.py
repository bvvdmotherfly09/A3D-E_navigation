"""同一时刻，真实 ssmap 表面 vs 我的离线回放表面：用完全相同的度量。"""
import sys, math, sqlite3, json, bisect
import numpy as np
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

def c2xyz(m):
    off={f.name:f.offset for f in m.fields}; n=m.width*m.height
    buf=np.frombuffer(bytes(m.data),dtype=np.uint8); out=np.empty((n,3),np.float32)
    for i,ax in enumerate(('x','y','z')):
        out[:,i]=np.ndarray((n,),dtype='<f4',buffer=buf,offset=off[ax],strides=(m.point_step,))
    return out

DB='bags/a3d_20261130_122621/bag/bag_0.db3'
con=sqlite3.connect(f'file:{DB}?mode=ro',uri=True)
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

def spans(P, thr=6, rmax=6.0):
    if len(P)==0: return np.zeros(0)
    out=[]; n,mm=24,5
    ang=np.arange(n)*2*math.pi/n
    ca,sa=np.cos(ang)[:,None],np.sin(ang)[:,None]
    lat=ca*P[None,:,1]-sa*P[None,:,0]; rad=ca*P[None,:,0]+sa*P[None,:,1]
    for i in range(n):
        ins=(np.abs(lat[i])<=0.285)&(rad[i]>=1.0)&(rad[i]<=rmax)
        if not ins.any(): continue
        rr,zz=rad[i][ins],P[ins,2]
        for k in range(mm):
            sel=(rr>=1.0+k)&(rr<2.0+k)
            if sel.sum()<thr: continue
            zk=zz[sel]; md=np.median(zk); kk=zk[np.abs(zk-md)<=0.35]
            if len(kk)<thr: continue
            out.append(float(kk.max()-kk.min()))
    return np.array(out)

print(f'{"t":>7} {"真实ssmap: 点数":>14} {"z极差中位":>9} {">0.45占比":>9} {"1-6m环带点":>10} {"覆盖密度(点/m2)":>13}')
for frac in (0.15,0.35,0.55,0.75,0.95):
    k=int(len(ss)*frac); ts,data=ss[k]
    Q=c2xyz(ser.deserialize_message(bytes(data),PointCloud2)); Q=Q[np.isfinite(Q).all(axis=1)]
    j=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[j]]
    x=float(d.get('x') or 0); y=float(d.get('y') or 0); yaw=float(d.get('yaw') or 0)
    dxy=Q[:,:2]-np.array([x,y]); c,s_=math.cos(yaw),math.sin(yaw)
    Qr=np.stack([c*dxy[:,0]+s_*dxy[:,1], -s_*dxy[:,0]+c*dxy[:,1], Q[:,2]],axis=1)
    rq=np.hypot(Qr[:,0],Qr[:,1])
    band=(rq>=1.0)&(rq<=6.0)
    P=Qr[band]
    key=np.rint(P/0.20).astype(np.int64); _,idx=np.unique(key,axis=0,return_index=True); Pd=P[np.sort(idx)]
    sp=spans(Pd)
    area=math.pi*(36-1)
    t=(ts/1e9)-1796012781.615
    print(f'{t:7.1f} {len(Q):14d} {np.median(sp):9.3f} {np.mean(sp>0.45):9.0%} {band.sum():10d} '
          f'{len(Pd)/area:13.1f}')
