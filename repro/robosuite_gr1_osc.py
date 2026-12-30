"""robosuite GR1: hand mass, arm gravity torque, and arm motion with the OSC controller.

usage: robosuite_gr1_osc.py [robot] [mass]   mass replaces the 0.5 kg of the right-hand geoms, e.g. 0.1
"""
import os, re, sys, numpy as np, mujoco
robot=sys.argv[1] if len(sys.argv)>1 else "GR1FixedLowerBody"
fix=sys.argv[2] if len(sys.argv)>2 else None
_o=mujoco.MjModel.from_xml_string
def load(x,*a,**k):
    x=re.sub(r'file="([^"]+)"',lambda k:'file="%s"'%os.path.relpath(k[1]),x)  # MuJoCo 3.3 cannot open non-ASCII paths on Windows
    x=re.sub(r'(mesh|texture|asset)dir="[^"]*"','',x)
    if fix: x=re.sub(r'(<geom name="gripper0_right_[^>]*?mass=")0\.5"',r'\g<1>%s"'%fix,x)
    return _o(x,*a,**k)
mujoco.MjModel.from_xml_string=staticmethod(load)
import robosuite as suite
from robosuite.controllers import load_composite_controller_config
cfg=load_composite_controller_config(controller="BASIC",robot=robot)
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
# hold 2 s with zero action, then give both arms the same end-effector command
r=env.robots[0]; site={s:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,"gripper0_%s_grip_site"%s) for s in("right","left")}
def run(act,n):
    sat={s:0 for s in site}
    for _ in range(n):
        env.step(act)
    return {s:d.site_xpos[i].copy() for s,i in site.items()}
p0={s:d.site_xpos[i].copy() for s,i in site.items()}
p1=run(np.zeros(env.action_dim),40)
print("drift 2s zero action (mm)",{s:np.round((p1[s]-p0[s])*1e3,1).tolist() for s in site})
split=r._action_split_indexes
act=np.zeros(env.action_dim)
for s in("right","left"): act[split[s][0]+2]=0.5
p2=run(act,20); 
print("same up command 1 s: moved (mm)",{s:np.round((p2[s]-p1[s])*1e3,1).tolist() for s in site})
p3=run(np.zeros(env.action_dim),20)
print("then hold 1 s: moved (mm)",{s:np.round((p3[s]-p2[s])*1e3,1).tolist() for s in site})
