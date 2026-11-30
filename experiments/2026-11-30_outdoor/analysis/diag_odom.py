import csv, math, bisect
import numpy as np
def f(v):
    try: return float(v)
    except: return float('nan')
for tag in ['a3d_20261130_122621','a3d_20261130_122925']:
    print('='*66); print(tag)
    od=list(csv.DictReader(open(f'/tmp/a3d1130_csv/{tag}_odom.csv')))
    gn=list(csv.DictReader(open(f'/tmp/a3d1130_csv/{tag}_gnss.csv')))
    sp=list(csv.DictReader(open(f'/tmp/a3d1130_csv/{tag}_setpoint.csv')))
    ot=[f(r['t']) for r in od]
    # 指令速度 vs 实际地速（用 GNSS 位移做参考，剔除转速大的时段）
    yaw=np.array([f(r['yaw']) for r in od]); vx=np.array([f(r['vx']) for r in od]); wz=np.array([f(r['wz']) for r in od])
    st_=[f(r['t']) for r in sp]; sv=[f(r['v']) for r in sp]
    cmd=[]; act=[]
    for a,b in zip(gn,gn[1:]):
        dt=f(b['t'])-f(a['t'])
        if not (0.8<dt<1.6): continue
        d=math.hypot(f(b['de'])-f(a['de']), f(b['dn'])-f(a['dn']))
        i=min(bisect.bisect_left(ot,f(a['t'])),len(ot)-1)
        if abs(wz[i])>0.25: continue            # 剔除转弯/自旋时段
        j=min(bisect.bisect_left(st_,f(a['t'])),len(st_)-1)
        cmd.append(sv[j]); act.append(d/dt)
    if cmd:
        cmd=np.array(cmd);act=np.array(act)
        m=cmd>0.05
        print(f'  直线段（|ω|<0.25 rad/s，GNSS 1 s 差分）样本 {m.sum()}')
        print(f'    指令速度 中位 {np.median(cmd[m]):.3f} m/s    GNSS 实测地速 中位 {np.median(act[m]):.3f} m/s')
        print(f'    → 指令/实测 = {np.median(cmd[m])/max(np.median(act[m]),1e-3):.2f}×  （odom 按指令积分 → 位移被放大同样的倍数）')
    # 陀螺零偏/航向漂移：静止段 yaw 变化
    still=[]
    for i in range(len(od)-1):
        if abs(vx[i])<0.01 and abs(wz[i])<0.01:
            still.append(i)
    if still:
        # 找最长静止段
        runs=[];cur=[still[0]]
        for a,b in zip(still,still[1:]):
            if b-a==1: cur.append(b)
            else: runs.append(cur);cur=[b]
        runs.append(cur)
        r=max(runs,key=len)
        if len(r)>50:
            dt=f(od[r[-1]]['t'])-f(od[r[0]]['t'])
            dy=abs((yaw[r[-1]]-yaw[r[0]]+math.pi)%(2*math.pi)-math.pi)
            print(f'  最长静止段 {dt:.1f}s：yaw 变化 {math.degrees(dy):.2f}°  → 等效零偏 {math.degrees(dy)/max(dt,1e-3)*60:.2f} °/min')
