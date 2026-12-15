"""CPU-only diagnostic run with simulator contact ground truth, no hardware bindings."""
from pathlib import Path
import argparse,csv,json,collections
import numpy as np
import mujoco as mj
from plant import init_model,limits,nom,names,legs,wheels
from candidate import DualPolicy,Handoff

def run(train,out,models,height,speed,spawn,action_ms=15):
    s=Handoff(height,speed)
    m,d,p,w=init_model(train,spawn)
    models.reset()
    q=m.jnt_qposadr[m.actuator_trnid[:,0]]
    v=m.jnt_dofadr[m.actuator_trnid[:,0]]
    wid=[m.body(n).id for n in ('lfwheel','rfwheel')]
    step=np.zeros(6)
    zeros=np.zeros(6)
    actions=collections.deque([zeros]*action_ms)
    sensors=collections.deque(maxlen=3)
    wheel_history=collections.deque([np.zeros(2)]*4,maxlen=4)
    knee,free=w['positive_power_rolloff_rad_s']
    frac=w['request_delay_ms']-2
    assert 0<=frac<1
    def sense():
        return np.r_[d.qvel[3:6]*.25,-d.body('base_link').xmat.reshape(3,3)[2],(d.qpos[q[:6]]-nom)[legs],.05*d.qvel[v[:6]]]
    sensors.extend([sense()]*3)
    trace=[];history=[];poses=[];pd=[];obs=[];raw=[];prehit=0;peak=0;entered=False
    for k in range(800+250):
        mode,cmd=s.command(k)
        o,h,y=models.infer(mode,sensors[0],cmd)
        obs.append(o);history.append(h);raw.append(y)
        prev=d.qvel[:3].copy()
        floor=middle=True
        bottom=False
        for sub in range(10):
            delayed=actions.popleft()
            actions.append(models.last)
            pos=d.qpos[q];vel=d.qvel[v]
            if sub%5==0:
                step[legs]=np.clip(20*(nom[legs]+.5*delayed[legs]-pos[legs])-vel[legs],-40,40)
                step[wheels]=np.clip(.1*(np.clip(delayed[wheels]*10,-150,150)-vel[wheels]),-3.9,3.9)
                pd.append(step.copy())
            wheel_history.append(step[wheels])
            wd=(1-frac)*wheel_history[-3]+frac*wheel_history[-4]
            d.ctrl[:6]=step
            d.ctrl[wheels]=wd*np.where(wd*vel[wheels]>0,np.clip((free-np.abs(vel[wheels]))/(free-knee),0,1),1)
            d.ctrl[6:]=np.clip(np.clip((.01-pos[6:])*150/.09,0,150)-50*vel[6:],0,150)
            mj.mj_step(m,d)
            sensors.append(sense())
            entered |= max(d.xpos[wid,0])>0
            ground=set();mid=set();side=False
            for i,contact in enumerate(d.contact):
                b1,b2=m.geom_bodyid[contact.geom]
                if min(b1,b2)!=0:continue
                body=max(b1,b2)
                force=np.zeros(6)
                mj.mj_contactForce(m,d,i,force)
                load=np.linalg.norm(force[:3])
                if load<=1:continue
                if body not in wid:
                    if entered:bottom=True
                    elif body==m.body('base_link').id:prehit=max(prehit,load)
                elif abs(contact.frame[2])>.7:
                    if abs(contact.pos[2])<=.015:ground.add(body)
                    if abs(contact.pos[2]-p['low_platform_m'])<=.015:mid.add(body)
                else:side=True
            floor &= len(ground)==2 and not side and not bottom
            middle &= len(mid)==2 and not side and not bottom
        mj.mj_forward(m,d)
        poses.append(d.qpos.copy())
        x,ypos=d.xpos[wid,0],d.xpos[wid,1]
        first=np.all(x>.015);second=np.all(x>limits(ypos,p)+.015)
        in_lane=np.all(np.abs(ypos)<=p['width_m']/2)
        R=d.body('base_link').xmat.reshape(3,3)
        angles=np.rad2deg([np.arctan2(R[2,1],R[2,2]),np.arcsin(np.clip(-R[2,0],-1,1))])
        acc=np.linalg.norm(d.qvel[:2]-prev[:2])/.01
        # Exact support surface is known only inside this flat-floor training tile.
        s.observe(k+1,past_first=first,past_second=second,in_lane=in_lane,mid_support=middle,
                  floor_zone=second and in_lane,floor_support=floor,bottom=bottom,fallen=R[2,2]<.1,
                  angles=angles,velocity=d.qvel[:3],yaw_rate=d.qvel[5],accel=acc)
        peak=max(peak,max(x)-.8)
        trace.append([k+1,(k+1)*.01,mode,cmd[0],cmd[2],*x,*angles,*d.qvel[:3],int(first),int(middle),
                      int(second),int(floor),int(bottom),s.ticks,s.soft,s.stop])
        if s.stop or (s.walk is None and k+1>=800) or (s.walk is not None and k+1>=s.walk+250):break
    pre=f'h{int(height*100)}_v{round(speed*10)}_spawn{spawn}'
    out.mkdir(exist_ok=True,parents=True)
    with (out/(pre+'.csv')).open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('tick sec model cmd_vx cmd_h x_left x_right roll pitch vx vy vz past_first mid_contact past_second final_contact bottom stable_ticks glitch_ticks stop'.split())
        writer.writerows(trace)
    np.savez_compressed(out/(pre+'.npz'),qpos=poses,obs=obs,history=history,actions=raw,torques_pd=pd)
    assert np.isfinite(poses).all() and np.isfinite(raw).all()
    assert np.array_equal(np.array(history)[1:,:100],np.array(history)[:-1,25:])
    assert np.array_equal(np.array(obs)[1:,19:],np.clip(np.array(raw)[:-1],-100,100))
    result=dict(case=pre,spawn=spawn,h=height,v=speed,delay_ms=action_ms,first=s.first,mid=s.mid,
                second=s.second,floor=s.floor,walk=s.walk,stop=s.stop or ('timeout' if s.walk is None else 'walk_end'),
                ticks=len(trace),prelip_N=round(float(prehit),1),max_after_edge_m=round(float(peak),3))
    if s.walk is not None and len(trace)>=s.walk+250:
        result['last_second_speed_peak']=max(np.hypot(r[9],r[10]) for r in trace[-100:])
        result['walk_peak_angle']=max(max(abs(r[7]),abs(r[8])) for r in trace[s.walk:])
    print(json.dumps(result),flush=True)
    return result

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('train',type=Path)
    parser.add_argument('out',type=Path)
    a=parser.parse_args()
    net=DualPolicy(a.train/'exports/fudan_ppo_down/20261215_center_opening_v8_model800_v3/policy.onnx',
                   a.train/'exports/fudan_ppo_walk/20261211_walk_lowh_wheeldr_model4400_v3/policy.onnx')
    summary=[run(a.train,a.out,net,h,v,spawn) for spawn in [1,2] for h in [.30,.35] for v in [1.5,1.8]]
    (a.out/'cases.json').write_text(json.dumps(summary,indent=2))
