import sys, math, sqlite3, json, bisect
import numpy as np
sys.path.insert(0,'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2, Imu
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
fr=con.execute(f'select timestamp,data from messages where topic_id={tid("/a3d/ssmap")} order by timestamp').fetchall()
imu=con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/imu")} order by timestamp').fetchall()
con.close()

# ---- 1) 相邻两帧 ssmap 同一格的高程变化（判断地图是否在"重影/抹开"）
print('=== 相邻 ssmap 帧：同一 (x,y) 格的高程变化 ===')
print(f'{"t":>8} {"共同格数":>8} {"|dz|中位":>9} {"|dz|p90":>8} {"|dz|>0.15m占比":>14}')
prev=None
samples=[]
for k in range(0,len(fr)):
    ts,data=fr[k]
    m=ser.deserialize_message(bytes(data),PointCloud2); P=cloud_to_xyz(m)
    P=P[np.isfinite(P).all(axis=1)]
    key=np.rint(P[:,:2]/0.15).astype(np.int64)
    d={}
    for kk,z in zip(map(tuple,key), P[:,2]): d[kk]=z
    if prev is not None:
        common=set(d)&set(prev)
        if len(common)>200:
            dz=np.array([abs(d[c]-prev[c]) for c in common])
            samples.append(dz)
            if k%8==0:
                print(f'{ts/1e9%100000:8.1f} {len(common):8d} {np.median(dz):9.3f} {np.percentile(dz,90):8.3f} '
                      f'{np.mean(dz>0.15):14.1%}')
    prev=d
if samples:
    allz=np.concatenate(samples)
    print(f'\n汇总：共同格 {len(allz)} 个样本  |dz|中位 {np.median(allz):.3f} m  p90 {np.percentile(allz,90):.3f} m  '
          f'超过 0.15 m 的占 {np.mean(allz>0.15):.1%}')

# ---- 2) /livox/imu 加速度计倾角抖动（水平化用的是它，没有低通）
print('\n=== /livox/imu 加速度计 up 向量抖动（代码直接 acc/|acc| 当重力，无低通）===')
ts_l=[];acc_l=[]
for ts,data in imu:
    m=ser.deserialize_message(bytes(data),Imu)
    a=np.array([m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z])
    ts_l.append(ts/1e9);acc_l.append(a)
A=np.array(acc_l); T=np.array(ts_l)
n=np.linalg.norm(A,axis=1); ok=n>1e-3
A=A[ok]/n[ok][:,None]; T=T[ok]
pitch=np.degrees(np.arctan2(-A[:,1],A[:,2]))
roll =np.degrees(np.arctan2(-A[:,0],A[:,2]))
print(f'样本 {len(T)}  时长 {T[-1]-T[0]:.1f}s')
print(f'pitch: mean {pitch.mean():+.2f}°  std {pitch.std():.2f}°  p5 {np.percentile(pitch,5):+.2f}  p95 {np.percentile(pitch,95):+.2f}')
print(f'roll : mean {roll.mean():+.2f}°  std {roll.std():.2f}°  p5 {np.percentile(roll,5):+.2f}  p95 {np.percentile(roll,95):+.2f}')
# 逐帧 jitter：1 s 窗口内 std
w=200
if len(A)>w*2:
    ps=[]
    for i in range(0,len(A)-w,w//2):
        seg=pitch[i:i+w]
        ps.append(seg.std())
    ps=np.array(ps)
    print(f'1 s 窗口内 pitch 抖动 std: 中位 {np.median(ps):.2f}°  p90 {np.percentile(ps,90):.2f}°  最大 {ps.max():.2f}°')
    rs=[]
    for i in range(0,len(A)-w,w//2):
        rs.append(roll[i:i+w].std())
    rs=np.array(rs)
    print(f'1 s 窗口内 roll  抖动 std: 中位 {np.median(rs):.2f}°  p90 {np.percentile(rs,90):.2f}°  最大 {rs.max():.2f}°')
