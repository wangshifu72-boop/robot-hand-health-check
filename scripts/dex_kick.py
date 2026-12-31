"""DexHand021: does a joint started on the two-step limit cycle settle again?
Kick speed v = limit / (b + 2 I / h) times a few factors; "shaking" = velocity still changes sign on nearly every step after 0.3 s.
usage: dex_kick.py side h_ms"""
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
for arm in (0,.005,.0095,.01,.015,.02): b,s=run(arm); print(f"{mujoco.__version__} {side} h {h*1e3:.1f} ms armature {arm}: shaking {b}/20 {s}",flush=True)
if h==.001:
    for kv in (.8,1.,1.2,2.): b,s=run(0,kv); print(f"{mujoco.__version__} {side} h 1.0 ms kv {kv}: shaking {b}/20 {s}",flush=True)
