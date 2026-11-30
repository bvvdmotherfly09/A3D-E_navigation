import sys, math, sqlite3, json, bisect
import numpy as np
sys.path.insert(0, 'A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from a3d_nav import a3d_core as core

def cloud_to_xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width*m.height
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
    out = np.empty((n,3), np.float32)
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

# prepare frames once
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

configs=[
 ('deployed            ', dict()),
 ('max_cell_height=1.00', dict(max_cell_height_range=1.00)),
 ('max_cell_height=2.00', dict(max_cell_height_range=2.00)),
 ('min_points=3       ', dict(min_points=3)),
 ('min_points=2       ', dict(min_points=2)),
 ('dbscan off         ', dict(dbscan_enabled=False)),
 ('min_path_cells=1   ', dict(min_path_cells=1)),
 ('r_pitch_down=20    ', dict(r_pitch_down_deg=20.0)),
 ('r_pitch_down=30/roll=20', dict(r_pitch_down_deg=30.0, r_roll_deg=20.0)),
 ('cell=0.5 (M=10)    ', dict(cell_size=0.5)),
 ('cell=2.0 (M=3)     ', dict(cell_size=2.0)),
 ('h>=1 cell needed   ', dict(min_path_cells=1, min_points=3)),
]
print(f'{"config":24} {"vc_mean":>7} {"vc_med":>6} {"cand_mean":>9} {"cand_med":>8} {"no_cand%":>8} {"h_med":>6}')
print(f'{"[bag recorded]":24} {"":>7} {np.median([c[2] for c in cases]):6.0f}')
for label,over in configs:
    kw=dict(dbscan_enabled=True); kw.update(over)
    p=core.A3DParams(**kw)
    vcs=[];cands=[];hmeds=[]
    for Pr,bearing,_ in cases:
        r=core.evaluate(Pr,p,bearing)
        vcs.append(int(r.n_valid_cells)); cands.append(int(sum(r.candidates))); hmeds.append(float(np.median(r.h)))
    print(f'{label:24} {np.mean(vcs):7.1f} {np.median(vcs):6.0f} {np.mean(cands):9.1f} {np.median(cands):8.0f} '
          f'{np.mean([c==0 for c in cands]):8.0%} {np.median(hmeds):6.2f}')
