"""LEAP (patched ranges): actuator forcerange +-0.95: step tracking, chatter, squeeze force. usage: leap_force.py <menagerie root>"""
import mujoco, numpy as np, sys
root=sys.argv[1]
def model(cap, scene=False, arm=0):
    s=mujoco.MjSpec.from_file(f"{root}/leap_hand/right_hand.xml")
    if scene: s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER,size=[.03,.08,0],pos=[0,0,0],name="cyl")
    m=s.compile(); m.opt.gravity[:]=0
    if cap: m.actuator_forcelimited[:]=1; m.actuator_forcerange[:]=[-cap,cap]
    m.dof_armature+=arm; return m
def run(label,cap,arm=0):
    m=model(cap,arm=arm); miss=osc=0; N=0; rise=[]; pk=0
    J=m.actuator_trnid[:,0]; Q=m.jnt_qposadr[J]; V=m.jnt_dofadr[J]
    for a in range(m.nu):
        for f in (0,.25,.5,.75,1):
            d=mujoco.MjData(m); lo,hi=m.actuator_ctrlrange[a]; t=lo+f*(hi-lo); d.ctrl[a]=t; r=None; N+=1
            while d.time<1:
                mujoco.mj_step(m,d); pk=max(pk,abs(d.actuator_force).max())
                if r is None and abs(d.qpos[Q[a]]-t)<.1*max(abs(t),.1): r=d.time
            if r: rise.append(r)
            free=not d.ncon; miss+=free and abs(d.qpos[Q[a]]-t)>.05; osc+=abs(d.qvel[V]).max()>1
    rng=np.random.default_rng(0); ch=tot=0
    d=mujoco.MjData(m); base=m.actuator_ctrlrange
    for k in range(40):
        d.ctrl[:]=base[:,0]+rng.random(m.nu)*np.ptp(base,axis=1)
        s=[]; 
        for _ in range(int(.2/m.opt.timestep)): mujoco.mj_step(m,d); s.append(np.sign(d.qvel[V])*(abs(d.qvel[V])>1))
        s=np.array(s); ch+=(s[1:]*s[:-1]<0).sum(); tot+=s[1:].size
    print(f"{mujoco.__version__} {label}: free misses {miss}/{N}, still moving after 1 s {osc}/{N}, peak torque {pk:.2f} N.m, median rise {1000*np.median(rise):.0f} ms, step-to-step sign flips under random targets {ch/tot:.2%}, warnings {sum(w.number for w in d.warning)}",flush=True)
for a in (("shipped",0),("cap 0.95",.95),("cap 0.95 + armature 0.001",.95,.001),("shipped + armature 0.001",0,.001)): run(*a)
m=model(0); print("timestep",m.opt.timestep,"kp",m.actuator_gainprm[0,0],"kv",m.actuator_biasprm[0,2],"damping",m.dof_damping[0],"frictionloss",m.dof_frictionloss[0])
