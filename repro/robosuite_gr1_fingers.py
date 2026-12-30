"""robosuite GR1: finger closing and finger joint inertia, right against left.

usage: robosuite_gr1_fingers.py [robot] [mass or -]
"""
import os, re, sys, numpy as np, mujoco
robot=sys.argv[1] if len(sys.argv)>1 else "GR1FixedLowerBody"
fix=sys.argv[2] if len(sys.argv)>2 and sys.argv[2]!="-" else None
MODE=sys.argv[3] if len(sys.argv)>3 else "basic"
_o=mujoco.MjModel.from_xml_string
def load(x,*a,**k):
    x=re.sub(r'file="([^"]+)"',lambda k:'file="%s"'%os.path.relpath(k[1]),x)  # MuJoCo 3.3 cannot open non-ASCII paths on Windows
    x=re.sub(r'(mesh|texture|asset)dir="[^"]*"','',x)
    if fix: x=re.sub(r'(<geom name="gripper0_right_[^>]*?mass=")0\.5"',r'\g<1>%s"'%fix,x)
    return _o(x,*a,**k)
mujoco.MjModel.from_xml_string=staticmethod(load)
import robosuite as suite
from robosuite.controllers import load_composite_controller_config
cfg=load_composite_controller_config(controller=(None if MODE=="default" else "BASIC"),robot=robot)
np.random.seed(0)
env=suite.make("Lift",robots=robot,has_renderer=False,has_offscreen_renderer=False,use_camera_obs=False,
    controller_configs=cfg,initialization_noise=None,horizon=1000,seed=0)
env.reset(); m=env.sim.model._model; d=env.sim.data._data
names=[m.body(i).name for i in range(m.nbody)]
print("robosuite",suite.__version__,"mujoco",mujoco.__version__,robot,"fix",fix,"act dim",env.action_dim)
for s in("right","left"):
    ids=[i for i,n in enumerate(names) if n.startswith("gripper0_"+s)]
    ee=[i for i,n in enumerate(names) if n.startswith("robot0") and s[0] in n and "hand" in n]
    print(s,"hand mass %.3f kg in %d bodies"%(m.body_mass[ids].sum(),len(ids)))
d.qvel[:]=0; mujoco.mj_forward(m,d)
print("%-44s %8s %8s"%("joint","gravity","limit"))
for a in range(m.nu):
    j=m.actuator_trnid[a,0]; n=m.joint(j).name
    if any(k in n for k in("shoulder","elbow","wrist")):
        print("%-44s %8.2f %s"%(n,d.qfrc_bias[m.jnt_dofadr[j]],m.actuator_ctrlrange[a]))
r=env.robots[0]; split=r._action_split_indexes; print("split",split)
print("controllers",{k:type(v).__name__ for k,v in r.composite_controller.part_controllers.items()})
def act0():
    a=np.zeros(env.action_dim)
    for s in("right","left"): a[split[s+"_gripper"][0]:split[s+"_gripper"][1]]=-1
    return a
def hinge(s): return [j for j in range(m.njnt) if m.joint(j).name.startswith("gripper0_"+s)]
if MODE!="default":
    for _ in range(20): env.step(act0())
    q0=d.qpos.copy(); tr={"right":[],"left":[]}; tq={"right":0,"left":0}
    a=act0()
    for s in tr: a[split[s+"_gripper"][0]:split[s+"_gripper"][1]]=1
    # record every physics step
    orig=env.sim.step
    def st(*x,**k):
        o=orig(*x,**k)
        for s in tr: tr[s].append([d.qpos[m.jnt_qposadr[j]] for j in hinge(s)])
        return o
    env.sim.step=st
    if hasattr(env.sim,"step2"):
        o2=env.sim.step2
        def st2(*x,**k):
            o=o2(*x,**k)
            for s in tr: tr[s].append([d.qpos[m.jnt_qposadr[j]] for j in hinge(s)])
            return o
        env.sim.step2=st2
    for _ in range(40): env.step(a)
    for s in tr:
        T=np.array(tr[s]); f=T[-1]-T[0]; t90=[]
        for i in range(T.shape[1]):
            if abs(f[i])>0.2: t90.append(np.argmax(np.abs(T[:,i]-T[0,i])>=0.9*abs(f[i]))*m.opt.timestep*1e3)
            else: t90.append(np.nan)
        print(s,"close: final",np.round(T[-1],2).tolist(),"t90 ms",np.round(t90,0).tolist(),"samples",len(T))
    print("finger dof inertia (M diag)",{s:np.round([float(d.qM[m.dof_Madr[m.jnt_dofadr[j]]])*1e4 for j in hinge(s)],2).tolist() for s in tr},"x1e-4")
