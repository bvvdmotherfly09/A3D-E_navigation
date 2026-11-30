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

cases=[]
for k in range(0,len(frames),max(1,len(frames)//40)):
    ts,data=frames[k]
    m=ser.deserialize_message(bytes(data),PointCloud2)
    P=cloud_to_xyz(m); P=P[np.isfinite(P).all(axis=1)]
    i=min(bisect.bisect_left(stts,ts),len(stts)-1); d=stmap[stts[i]]
    yaw=float(d.get('yaw') or 0.0)
    bearing=wrap(math.atan2(float(d['goal'][1])-float(d.get('y') or 0),float(d['goal'][0])-float(d.get('x') or 0))-yaw)
    dxy=P[:,:2]-np.array([float(d.get('x') or 0),float(d.get('y') or 0)])
    c,s_=math.cos(yaw),math.sin(yaw)
    Pr=np.stack([c*dxy[:,0]+s_*dxy[:,1],-s_*dxy[:,0]+c*dxy[:,1],P[:,2]],axis=1)
    rr=np.hypot(Pr[:,0],Pr[:,1]); Pr=Pr[(rr>=0.5)&(rr<=12.0)]
    key=np.rint(Pr/0.20).astype(np.int64)
    _,idx=np.unique(key,axis=0,return_index=True); Pr=Pr[np.sort(idx)]
    cases.append((Pr,bearing,int(d.get('valid_cells') or 0)))

def variant(Pr,bearing,p,mode):
    r=core.evaluate(Pr,p,bearing)
    m=p.n_cells
    observed=r.counts>=p.min_points
    cell_idx=np.arange(m)[None,:]
    usable=observed&(cell_idx<r.first_bad[:,None])
    n_u=usable.sum(axis=1)
    if mode=='ge2':  h=np.where(n_u>=2,(r.ti*usable).sum(axis=1)/np.maximum(n_u,1),0.0); need=2
    elif mode=='ge1':h=np.where(n_u>=1,(r.ti*usable).sum(axis=1)/np.maximum(n_u,1),0.0); need=1
    else: raise ValueError
    lam=core.steering_weights(p.n_sectors,core.sector_index(bearing,p.n_sectors),
                              p.steering_mode,p.lambda_min,p.lambda_max,p.sigmoid_k,p.sigmoid_center_frac)
    align=np.maximum(0.0,np.cos(r.angles-bearing))
    attr=lam*h**2*align**2
    cand=(r.flatness>=p.flatness_threshold)&(n_u>=need)
    if np.any(cand):
        best=int(np.argmax(np.where(cand,attr,-np.inf))); vr=float(np.clip(h[best],0,1)); th=float(r.angles[best])
    else:
        best=-1; vr=0.0; th=0.0
    return int(n_u.sum()), int(cand.sum()), (best>=0 and vr>=0.005)

rows=[
 ('deployed:  h needs >=2 usable, min_path_cells=2', core.A3DParams(dbscan_enabled=True, min_path_cells=2),'ge2'),
 ('h needs >=1 usable,             min_path_cells=2', core.A3DParams(dbscan_enabled=True, min_path_cells=2),'ge1'),
 ('h needs >=1 usable,             min_path_cells=1', core.A3DParams(dbscan_enabled=True, min_path_cells=1),'ge1'),
 ('+ max_cell_height 1.00 / >=1 / mpc=1',
   core.A3DParams(dbscan_enabled=True, min_path_cells=1, max_cell_height_range=1.00),'ge1'),
 ('+ cell=0.5 M=10 / >=1 / mpc=1',
   core.A3DParams(dbscan_enabled=True, min_path_cells=1, cell_size=0.5),'ge1'),
 ('+ r_pitch_down=20,roll=20,cell=0.5,mpc=1',
   core.A3DParams(dbscan_enabled=True, min_path_cells=1, cell_size=0.5,
                  r_pitch_down_deg=20.0, r_roll_deg=20.0),'ge1'),
]
print(f'{"variant":52} {"vc":>5} {"cand":>5} {"drivable%":>10}')
for label,p,mode in rows:
    vcs=[];cs=[];dr=[]
    for Pr,b,_vc0 in cases:
        vc,c,dv=variant(Pr,b,p,mode); vcs.append(vc); cs.append(c); dr.append(dv)
    print(f'{label:52} {np.mean(vcs):5.1f} {np.mean(cs):5.1f} {np.mean(dr):10.0%}')
