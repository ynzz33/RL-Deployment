"""CPU diagnostic plant using the old chassis MJCF and central opening, never device I/O."""
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares

names=('lf0','lf00','lfwheel','rf0','rf00','rfwheel')
nom=np.array([-.6047205544565015,.6083241726212976,0,.6047205544560037,-.6083241726229305,0])
legs=[0,1,3,4]
wheels=[2,5]

def init_model(train, reset=1, *, step_distance=None):
    env=train/'mjlab_training/src/ct_mjlab/envs/chuanliantui'
    course=json.loads((env/'fudan_ppo_down/measured_profile.json').read_text())
    xml=train/'resources/robots/chuanliantui_new_1/mjlab/chuanliantui.xml'
    wheel=json.loads((xml.parent/'wheel_fitted_g1_symmetric.json').read_text())
    spec=mj.MjSpec.from_file(str(xml))
    for i,n in enumerate(('lfwheel','rfwheel')):
        j=spec.joint(n)
        j.armature=wheel['armature'][i]
        j.damping[0]=wheel['damping'][i]
        j.frictionloss=wheel['frictionloss'][i]
        u=spec.actuator(n+'_motor')
        u.gaintype=mj.mjtGain.mjGAIN_FIXED
        u.gainprm[:]=0
        u.gainprm[0]=1
    low=course['low_platform_m']
    lip=low+course['drop_m']
    top=lip-course['lip_rise_m']
    thick=course['lip_thickness_m']
    h=course['width_m']/2
    def box(name,x0,x1,z,width,color):
        spec.worldbody.add_geom(name=name,type=mj.mjtGeom.mjGEOM_BOX,
            pos=[(x0+x1)/2,0,(z-.10)/2],size=[(x1-x0)/2,width,(z+.10)/2],rgba=color)
    box('floor',-8,8,0,2,[.21,.25,.30,1])
    if step_distance is not None:
        top=0.
        box('platform',0,2.09,.2,1.148/2,[.25,.54,.48,1])
    else:
        box('approach',-thick-course['approach_length_m'],-thick,top,h,[.30,.40,.49,1])
        box('lip',-thick,0,lip,h,[.86,.48,.20,1])
        left,ly=course['apron_taper']['left']
        right,ry=course['apron_taper']['right']
        depth=course['landing_depth_m']
        corners=[(0,-h),(left,-h),(depth,ly),(depth,ry),(right,h),(0,h)]
        vertices=[k for z in (-.06,low) for x,y in corners for k in (x,y,z)]
        spec.add_mesh(name='mid_shape',uservert=vertices)
        spec.worldbody.add_geom(name='middle',type=mj.mjtGeom.mjGEOM_MESH,meshname='mid_shape',rgba=[.25,.54,.48,1])
    m=spec.compile()
    m.opt.timestep=.001
    m.opt.integrator=mj.mjtIntegrator.mjINT_IMPLICITFAST
    m.opt.solver=mj.mjtSolver.mjSOL_NEWTON
    m.opt.iterations=100
    m.opt.tolerance=1e-10
    m.opt.cone=mj.mjtCone.mjCONE_ELLIPTIC
    m.opt.impratio=10
    m.geom_friction[:,0]=.8
    d=mj.MjData(m)
    assert m.neq==6 and m.nu==8
    q=[m.joint(n).qposadr[0] for n in names]
    d.qpos[q]=nom
    d.qpos[:3]=0
    for side,letter in [('left','l'),('right','r')]:
        js=[m.joint(letter+n) for n in ('f1','f01','f02','f03')]
        ids=[j.qposadr[0] for j in js]
        def fun(a):
            d.qpos[ids]=a
            mj.mj_kinematics(m,d)
            return np.concatenate([d.site(side+'_rear_pin'+i).xpos-d.site(side+'_front_pin'+i).xpos for i in '12'])
        sol=least_squares(fun,d.qpos[ids].copy(),bounds=np.array([j.range for j in js]).T,gtol=1e-13,xtol=1e-13,ftol=1e-13)
        assert abs(fun(sol.x)).max()<1e-8
        delta=d.body(letter+'f0').xmat.reshape(3,3).T@(d.site(side+'_gas_spring_lower').xpos-d.site(side+'_gas_spring_upper').xpos)
        quat=m.body(side+'_spring1').quat
        d.joint(side+'_spring1_joint').qpos[0]=np.arctan2(delta[0],delta[2])-2*np.arctan2(quat[2],quat[0])
        d.joint(side+'_spring2_joint').qpos[0]=np.hypot(delta[0],delta[2])-m.body(side+'_spring2').pos[2]
    mj.mj_forward(m,d)
    assert max(np.linalg.norm(d.site(s+'_spring_tip').xpos-d.site(s+'_gas_spring_lower').xpos) for s in ('left','right'))<1e-7
    bottoms=[]
    for i in range(m.ngeom):
        if m.geom_bodyid[i] not in [m.body('lfwheel').id,m.body('rfwheel').id] or not m.geom_contype[i]:continue
        mesh=m.geom_dataid[i]
        start=m.mesh_vertadr[mesh]
        vert=m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
        bottoms.append((vert@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i])[:,2].min())
    d.qpos[0]=-step_distance if step_distance is not None else -thick-(course['approach_length_m']-.22 if reset==1 else .64)
    d.qpos[2]=top-min(bottoms)+.002
    mj.mj_forward(m,d)
    return m,d,course,wheel

def limits(y,p):
    width=p['width_m']/2
    x1,y1=p['apron_taper']['left']
    x2,y2=p['apron_taper']['right']
    length=p['landing_depth_m']
    return length-np.maximum(0,y1-y)*(length-x1)/(y1+width)-np.maximum(0,y-y2)*(length-x2)/(width-y2)
