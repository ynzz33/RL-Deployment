"""单级平台 CPU 对照。使用仿真接触真值，绝不连接车载设备。"""
import argparse
import collections
import csv
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
import mujoco as mj

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'down_validation'))
from plant import init_model,nom,legs,wheels
from candidate import DualPolicy


def trial(args,models,distance,slow_first,observer=None):
    m,d,_,wheel=init_model(args.train,step_distance=distance)
    models.reset()
    q=m.jnt_qposadr[m.actuator_trnid[:,0]]
    v=m.jnt_dofadr[m.actuator_trnid[:,0]]
    ids=[m.body(n).id for n in ('lfwheel','rfwheel')]
    platform=m.geom('platform').id
    def sense():
        return np.r_[d.qvel[3:6]*.25,-d.body('base_link').xmat.reshape(3,3)[2],
                     (d.qpos[q[:6]]-nom)[legs],.05*d.qvel[v[:6]]]
    def contact():
        top=set()
        side=False
        other=0.
        for i,c in enumerate(d.contact):
            b1,b2=m.geom_bodyid[c.geom]
            if min(b1,b2)!=0:continue
            body=max(b1,b2)
            force=np.zeros(6)
            mj.mj_contactForce(m,d,i,force)
            load=np.linalg.norm(force[:3])
            if body not in ids:
                other=max(other,float(load))
            elif load>1:
                if abs(c.frame[2])<=.7:side=True
                elif platform in c.geom and abs(c.pos[2]-.2)<.015:top.add(body)
        x=d.xpos[ids,0]
        lane=bool(np.all(abs(d.xpos[ids,1])<=.574) and np.all(x<=2.09))
        return (1,*x,int(lane),int(ids[0] in top),int(ids[1] in top),int(side),other)
    zeros=np.zeros(6)
    actions=collections.deque([zeros]*15)
    sensors=collections.deque([sense()]*3,maxlen=3)
    wh=collections.deque([np.zeros(2)]*4,maxlen=4)
    fraction=wheel['request_delay_ms']-2
    knee,free=wheel['positive_power_rolloff_rad_s']
    torque=zeros.copy()
    stable=0
    trigger=handoff=None
    traces=[];contacts=[];hist=[];observations=[];outputs=[];samples=[]
    stop='timeout'
    for k in range(750):
        mode='walk' if k<50 or handoff is not None else 'step'
        if mode=='step':
            # 以 0.4 秒线性降速作为单独的诊断对照，不覆盖正式仿真切换顺序。
            vx=1.5 if trigger is None or observer is not None else max(0.,1.5*(1-(k-trigger+1)/40))
            h=.35
        elif handoff is None:
            vx,h=0.,.26
        else:
            vx,h=0.,max(.30,.35-.05*(k-handoff)/50)
        o,history,y=models.infer(mode,sensors[0],(vx,0.,h))
        observations.append(o);hist.append(history);outputs.append(y)
        supported=True;impact=0.;in_bounds=True
        for sub in range(10):
            vz=d.qvel[2]
            delayed=actions.popleft()
            actions.append(models.last)
            pos=d.qpos[q];vel=d.qvel[v]
            if sub%5==0:
                torque[legs]=np.clip(20*(nom[legs]+.5*delayed[legs]-pos[legs])-vel[legs],-40,40)
                torque[wheels]=np.clip(.1*(np.clip(delayed[wheels]*10,-150,150)-vel[wheels]),-3.9,3.9)
            wh.append(torque[wheels])
            wd=(1-fraction)*wh[-3]+fraction*wh[-4]
            d.ctrl[:6]=torque
            d.ctrl[wheels]=wd*np.where(wd*vel[wheels]>0,np.clip((free-np.abs(vel[wheels]))/(free-knee),0,1),1)
            d.ctrl[6:]=np.clip(np.clip((.01-pos[6:])*150/.09,0,150)-50*vel[6:],0,150)
            mj.mj_step(m,d)
            sensors.append(sense())
            s=contact()
            if mode=='step':
                contacts.append(s)
                rot=d.body('base_link').xmat.reshape(3,3)
                dz=d.body('base_link').xpos[2]-d.xpos[ids,2].mean()
                # 仅轮底受力和传感器等价量进入估计器，不传入轮心越沿位置或台面标签。
                forces=[0.,0.]
                for i,c in enumerate(d.contact):
                    b1,b2=m.geom_bodyid[c.geom]
                    body=max(b1,b2)
                    if min(b1,b2)==0 and body in ids:
                        force=np.zeros(6)
                        mj.mj_contactForce(m,d,i,force)
                        forces[ids.index(body)]+=abs(c.frame[2])*abs(force[0])
                n=len(samples)
                samples.append((n,int(n%10==0),(n+1)*1000000,vx,
                                vel[2]*.0525,-vel[5]*.0525,*forces,
                                np.arcsin(np.clip(-rot[2,0],-1,1)),np.arctan2(rot[2,1],rot[2,2]),
                                d.qvel[4],(d.qvel[2]-vz)*1000,dz,1))
            supported &= bool(min(s[1:3])>=.15 and all(s[3:6]) and not s[6] and s[7]<=1.)
            impact=max(impact,s[7])
            in_bounds &= bool(s[3])
        mj.mj_forward(m,d)
        R=d.body('base_link').xmat.reshape(3,3)
        roll,pitch=np.rad2deg([np.arctan2(R[2,1],R[2,2]),np.arcsin(np.clip(-R[2,0],-1,1))])
        speed=float(np.linalg.norm(d.qvel[:2]))
        if mode=='step':
            stable=stable+1 if supported else 0
            if stable==30 and trigger is None:trigger=k+1
            if observer is not None:
                observer.stdin.write(''.join(' '.join(map(str,row))+'\n' for row in samples[-10:]))
                observer.stdin.flush()
                if int(observer.stdout.readline())==4:handoff=k+1
            elif trigger is not None and (not slow_first or (vx==0 and stable>=30)):handoff=k+1
        traces.append((k,mode,vx,h,*d.xpos[ids,0],speed,roll,pitch,impact,int(supported),stable))
        if not np.isfinite(d.qpos).all():raise ValueError('nonfinite state')
        if R[2,2]<.1:stop='fallen';break
        if not in_bounds:stop='out_of_lane';break
        if handoff is not None and k>=handoff+249:stop='observed';break
    if not contacts:raise ValueError('failed before entering Step')
    replay=''.join(' '.join(map(str,row))+'\n' for row in contacts)
    confirm=int(subprocess.check_output([args.exe,'--contacts'],input=replay,text=True))
    if confirm!=(0 if trigger is None else (trigger-50)*10):raise ValueError('C++ landing differs')
    sensor_text=''.join(' '.join(map(str,row))+'\n' for row in samples)
    obs_result=subprocess.check_output([args.exe,'--estimate'],input=sensor_text,text=True).splitlines()
    name=('auto' if observer is not None else 'slow' if slow_first else 'direct')+'_'+str(round(distance*100))
    with (args.out/(name+'.csv')).open('w',newline='') as f:
        w=csv.writer(f);w.writerow('tick mode cmd_v cmd_h left_x right_x speed roll pitch body_leg_peak_N support stable'.split())
        w.writerows(traces)
    np.savez_compressed(args.out/(name+'.npz'),obs=observations,history=hist,actions=outputs,contacts=contacts,samples=samples)
    (args.out/(name+'.observer.txt')).write_text('\n'.join(obs_result)+'\n')
    if not np.array_equal(np.array(hist)[1:,:100],np.array(hist)[:-1,25:]):raise ValueError('history break')
    last=max(r[6] for r in traces[-100:]) if stop=='observed' else None
    verdict=bool(stop=='observed' and last<=.12 and all(r[10] for r in traces[-100:])
                 and all(max(abs(r[7]),abs(r[8]))<=5 and r[9]<=1 for r in traces[handoff:]))
    return dict(case=name,trigger_tick=trigger,walk_tick=handoff,stop=stop,
                last_second_peak_mps=last,diagnostic_parking=verdict,peak_nonwheel_n=max(t[9] for t in traces))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for n in ('train','models','exe','out'):parser.add_argument(n,type=Path)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    models=DualPolicy(args.models/'step/policy.onnx',args.models/'walk/policy.onnx',profile='step')
    cases=[]
    for d0 in (.65,1.1,1.5):
        for slow in (False,True):
            cases.append(trial(args,models,d0,slow))
            print(cases[-1],flush=True)
        with subprocess.Popen([args.exe,'--stream-estimate'],text=True,stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE) as observer:
            cases.append(trial(args,models,d0,False,observer))
            observer.stdin.close()
            if observer.wait(timeout=10):raise ValueError('estimator process')
            print(cases[-1],flush=True)
            case=cases[-1]
            if case['trigger_tick'] is None or case['walk_tick'] is None or case['walk_tick']<case['trigger_tick']:
                raise ValueError('missing or premature handback')
    (args.out/'cases.json').write_text(json.dumps(cases,indent=2),encoding='utf-8')
