"""For models without usable position actuators: rest overlaps, 2 s free drift, and per-joint reach with a constant torque.
usage: passive.py model.xml torque [name filter]"""
import sys, mujoco, numpy as np
p,T=sys.argv[1],float(sys.argv[2]); flt=sys.argv[3] if len(sys.argv)>3 else ""
s=mujoco.MjSpec.from_file(p)
for j in list(s.joints):
    if j.type==mujoco.mjtJoint.mjJNT_FREE: s.delete(j)
for k in list(s.keys): s.delete(k)
m=s.compile(); m.opt.gravity[:]=0; m.opt.disableflags|=mujoco.mjtDisableBit.mjDSBL_ACTUATION
d=mujoco.MjData(m); mujoco.mj_forward(m,d)
nm=lambda g:m.body(m.geom_bodyid[g]).name
def pairs(d):
    P={}
    for c in d.contact:
        if c.dist<0: k=nm(c.geom[0])+" - "+nm(c.geom[1]); P[k]=min(P.get(k,0),round(1000*c.dist,2))
    return P
print(p,"mass %.3f"%m.body_mass.sum(),"njnt",m.njnt,"nu",m.nu,"excludes",m.nexclude,"rest",pairs(d))
q=d.qpos.copy()
while d.time<2: mujoco.mj_step(m,d)
print(" free drift %.3f rad"%abs(d.qpos-q).max())
m.opt.integrator=mujoco.mjtIntegrator.mjINT_IMPLICITFAST; m.dof_damping[:]=np.maximum(m.dof_damping,.05)
for j in range(m.njnt):
    n=m.joint(j).name
    if flt and not any(f in n for f in flt.split(",")) or m.jnt_type[j]<2: continue
    lo,hi=m.jnt_range[j]; a=m.jnt_qposadr[j]; v=m.jnt_dofadr[j]; out=[]
    # freeze every other joint so only this one moves; add damping so light links stay stable
    for sg,lim in ((-1,lo),(1,hi)):
        d=mujoco.MjData(m); q0=d.qpos.copy(); 
        while d.time<1:
            x=d.qpos[a]; w=d.qvel[v]; d.qpos[:]=q0; d.qpos[a]=x; d.qvel[:]=0; d.qvel[v]=w; d.qfrc_applied[v]=sg*T; mujoco.mj_step(m,d)
            if (d.qpos[a]-lim)*sg>=0: break
        r=d.qpos[a]
        if (lim-r)*sg>.03: out.append((round(float(lim),3),round(float(r),3),pairs(d)))
    if out: print("  ",n,"limit, reached, contacts:",out)
