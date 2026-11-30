import sys, math, sqlite3, json, bisect
import numpy as np
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from a3d_nav import a3d_core as core

def cloud_to_xyz(m):
    off={f.name:f.offset for f in m.fields}; n=m.width*m.height
    buf=np.frombuffer(bytes(m.data),dtype=np.uint8); out=np.empty((n,3),np.float32)
    for i,ax in enumerate(('x','y','z')):
        out[:,i]=np.ndarray((n,),dtype='<f4',buffer=buf,offset=off[ax],strides=(m.point_step,))
    return out

db=sys.argv[1]
con=sqlite3.connect(f'file:{db}?mode=ro',uri=True)
names={t:n for t,n in con.execute('select id,name from topics')}
def tid(t): return [k for k,n in names.items() if n==t][0]
frames=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/ssmap")} order by timestamp').fetchall()
stat=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/status")} order by timestamp').fetchall()
con.close()
stmap={}
for ts,d in stat:
    try: stmap[ts]=json.loads(ser.deserialize_message(bytes(d),String).data)
    except Exception: pass
stts=sorted(stmap)
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi

print('=== local-map 质量：ssmap 在机器人周围 1–6 m 的填充度 / 高程一致性 ===')
print(f'{"t":>8} {"pts_total":>9} {"pts_1-6m":>8} {"cover%":>7} {"z_p90-p10(全)":>13} {"z_p90-p10(<3m)":>14} {"z 双峰?":>8}')
covers=[]; spreads=[]; spreads_near=[]
for k in range(0,len(frames),max(1,len(frames)//18)):
    ts,data=frames[k]
    m=ser.deserialize_message(bytes(data),PointCloud2)
    P=cloud_to_xyz(m); P=P[np.isfinite(P).all(axis=1)]
    i=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[i]]
    x=float(d.get('x') or 0); y=float(d.get('y') or 0); yaw=float(d.get('yaw') or 0)
    dxy=P[:,:2]-np.array([x,y]); c,s_=math.cos(yaw),math.sin(yaw)
    Pr=np.stack([c*dxy[:,0]+s_*dxy[:,1],-s_*dxy[:,0]+c*dxy[:,1],P[:,2]],axis=1)
    r=np.hypot(Pr[:,0],Pr[:,1])
    near=(r>=1.0)&(r<=6.0); Q=Pr[near]
    # 覆盖度：0.25 m 栅格在环带内的占用率
    if len(Q):
        key=np.rint(Q[:,:2]/0.25).astype(np.int64)
        uniq=len(np.unique(key,axis=0))
        area=math.pi*(36-1); cov=min(1.0, uniq*0.0625/area)
        z=Q[:,2]; sp=np.percentile(z,90)-np.percentile(z,10)
        Qn=Q[r[near]<=3.0]
        spn=(np.percentile(Qn[:,2],90)-np.percentile(Qn[:,2],10)) if len(Qn)>20 else float('nan')
        # 双峰检测：z 直方图在 ±0.10 m 内是否出现两个相隔 >0.25 m 的峰
        hist,edges=np.histogram(z,bins=40)
        peaks=[j for j in range(1,len(hist)-1) if hist[j]>3 and hist[j]>=hist[j-1] and hist[j]>=hist[j+1]]
        two = len(peaks)>=2 and (edges[peaks[-1]]-edges[peaks[0]])>0.25
    else:
        uniq=cov=sp=spn=float('nan'); two=False
    covers.append(cov); spreads.append(sp); spreads_near.append(spn)
    print(f'{ts/1e9%100000:8.1f} {len(P):9d} {len(Q):8d} {cov*100:6.0f}% {sp:13.3f} {spn:14.3f} {str(two):>8}')
print()
print(f'覆盖度中位 {np.nanmedian(covers):.0%}   1–6 m 全带 z 极差中位 {np.nanmedian(spreads):.3f} m   <3 m z 极差中位 {np.nanmedian(spreads_near):.3f} m')
