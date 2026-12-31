"""DexHand021: does a joint started on the two-step limit cycle settle again?
Kick speed v = limit / (b + 2 I / h) times a few factors; "shaking" = velocity still changes sign on nearly every step after 0.3 s.
usage: dex_kick2.py side h_ms armature [...]   (also: step targets that end shaking, rise time)"""
import sys, mujoco, numpy as np
side,h=sys.argv[1],float(sys.argv[2])*1e-3; P=f"third_party/up/dexrobot_mujoco/dexrobot_mujoco/models/dexhand021_{side}.xml"
def run(arm,kv=50):
    m=mujoco.MjModel.from_xml_path(P); m.opt.timestep=h; m.dof_armature[:]+=arm; m.actuator_biasprm[:,2]=-kv
    d=mujoco.MjData(m); mujoco.mj_forward(m,d); M=np.zeros((m.nv,m.nv)); 
    for i in range(m.nv):
        e=np.zeros(m.nv); e[i]=1; r=np.zeros(m.nv); mujoco.mj_mulM(m,d,r,e); M[i]=r
    bad=0; amp=[]
    for a in range(m.nu):
        j=m.actuator_trnid[a,0]; v=m.jnt_dofadr[j]; q=m.jnt_qposadr[j]; lo,hi=m.actuator_ctrlrange[a]; L=m.jnt_actfrcrange[j][1]; hit=0
        for f in (.7,1.,1.3):
            d=mujoco.MjData(m); t=.5*(lo+hi); s=L/(m.dof_damping[v]+2*M[v,v]/h); d.ctrl[a]=t; d.qvel[v]=f*s; d.qpos[q]=t-f*s*h/2; V=[]
            while d.time<.35:
                mujoco.mj_step(m,d)
                if d.time>.3: V.append(d.qvel[v])
            V=np.array(V)
            if np.mean(V[1:]*V[:-1]<0)>.8 and abs(V).max()>.02: hit=1; amp.append(abs(V).max()/s)
        bad+=hit
    return bad,(f"amplitude / formula {np.median(amp):.2f}" if amp else "")

def steps(arm):
    m=mujoco.MjModel.from_xml_path(P); m.opt.timestep=h; m.dof_armature[:]+=arm; bad=miss=0; rise=[]
    for a in range(m.nu):
        j=m.actuator_trnid[a,0]; v=m.jnt_dofadr[j]; q=m.jnt_qposadr[j]; lo,hi=m.actuator_ctrlrange[a]
        for f in (.25,.5,.75,1.):
            d=mujoco.MjData(m); d.ctrl[a]=f*hi; V=[]; r=None
            while d.time<.6:
                mujoco.mj_step(m,d)
                if r is None and d.qpos[q]>.9*f*hi: r=d.time
                if d.time>.55: V.append(d.qvel[v])
            V=np.array(V); bad+=np.mean(V[1:]*V[:-1]<0)>.8 and abs(V).max()>.02; miss+=abs(d.qpos[q]-f*hi)>.1*(hi-lo)
            if r: rise.append(r)
    return bad,miss,np.median(rise)*1e3
for x in sys.argv[3:]:
    arm=float(x); b,_=run(arm); c,e,r=steps(arm); print(f"{mujoco.__version__} {side} h {h*1e3:.1f} ms armature {arm}: started on the cycle, still shaking {b}/20; step targets ending in shaking {c}/80, missed {e}/80; rise {r:.0f} ms",flush=True)
