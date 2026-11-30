import sys, math, sqlite3, bisect
import numpy as np
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2, Imu
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
from a3d_nav.a3d_core import fit_plane_normal, slopes_from_normal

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
lid=con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/lidar")} order by timestamp').fetchall()
imu=con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/imu")} order by timestamp').fetchall()
con.close()

it=[];ip=[];ir=[]
for ts,data in imu:
    m=ser.deserialize_message(bytes(data),Imu)
    a=np.array([m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z])
    n=np.linalg.norm(a)
    if n<1e-3: continue
    a=a/n
    it.append(ts); ip.append(math.degrees(math.atan2(-a[1],a[2]))); ir.append(math.degrees(math.atan2(-a[0],a[2])))
it=np.array(it);ip=np.array(ip);ir=np.array(ir)

print(f'{"t":>8} {"npts":>6} {"地面pitch":>10} {"地面roll":>9} {"IMU pitch":>10} {"IMU roll":>9} {"Δpitch":>8} {"Δroll":>8}')
dp=[];dr=[]
for k in range(0,len(lid),max(1,len(lid)//25)):
    ts,data=lid[k]
    m=ser.deserialize_message(bytes(data),PointCloud2)
    P=cloud_to_xyz(m); P=P[np.isfinite(P).all(axis=1)]
    r=np.hypot(P[:,0],P[:,1])
    # 近场地面带：2–6 m、lidar 高 0.195 m，地面 z≈-0.195
    g=P[(r>=2.0)&(r<=6.0)&(P[:,2]>-0.45)&(P[:,2]<-0.05)]
    if len(g)<300: continue
    nrm=fit_plane_normal(g)
    gp,gr=slopes_from_normal(nrm,'directional')
    gp=math.degrees(gp); gr=math.degrees(gr)
    j=bisect.bisect_left(it,ts); j=min(j,len(it)-1)
    dpi=gp-ip[j]; dri=gr-ir[j]
    dp.append(dpi); dr.append(dri)
    if len(dp)%2==1:
        print(f'{ts/1e9%100000:8.1f} {len(g):6d} {gp:+10.2f} {gr:+9.2f} {ip[j]:+10.2f} {ir[j]:+9.2f} {dpi:+8.2f} {dri:+8.2f}')
dp=np.array(dp);dr=np.array(dr)
print()
print(f'地面拟合 pitch: std {np.std(dp-np.mean(dp)+np.mean(ip)):.2f}°  范围 [{np.min(dp-np.mean(dp)-0):.2f}]')
print(f'Δ = 地面 - IMU:  pitch mean {dp.mean():+.2f}°  std {dp.std():.2f}°   roll mean {dr.mean():+.2f}°  std {dr.std():.2f}°')
print('  （若地面本身很平，地面 pitch/roll 应该稳定；Δ 的 std 就是"水平化把点云拧歪了多少"）')
