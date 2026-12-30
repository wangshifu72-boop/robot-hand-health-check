"""robosuite GR1: error to an end-effector target with the default WHOLE_BODY_MINK_IK controller.

Needs mink, and robosuite/examples/third_party_controller on PYTHONPATH.
usage: robosuite_gr1_whole_body.py [robot] [mass]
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
import mink_controller
from robosuite.controllers import load_composite_controller_config
cfg=load_composite_controller_config(controller=None,robot=robot)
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
r=env.robots[0]; site={k:mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,"gripper0_%s_grip_site"%k) for k in("right","left")}
print("controller",type(r.composite_controller).__name__,{k:type(v).__name__ for k,v in r.composite_controller.part_controllers.items()})
sp=r.composite_controller._whole_body_controller_action_split_indexes if hasattr(r.composite_controller,"_whole_body_controller_action_split_indexes") else r._action_split_indexes
print("split",sp,"dim",env.action_dim)
from scipy.spatial.transform import Rotation as R
base=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,"robot0_center") 
def act(tgt):
    a=np.zeros(env.action_dim); ob=r.composite_controller
    b=m.body("robot0_base").id; bp,bo=d.xpos[b].copy(),d.xmat[b].reshape(3,3).copy()
    for s2,(p,Q) in tgt.items():
        i=sp[s2]; a[i[0]:i[0]+3]=bo.T@(p-bp); a[i[0]+3:i[0]+6]=R.from_matrix(bo.T@Q).as_rotvec()
    return a
t0={k:(d.site_xpos[i].copy(),d.site_xmat[i].reshape(3,3).copy()) for k,i in site.items()}
for name,dz in(("hold",0.),("up 0.1 m",.1)):
    tg={k:(p+[0,0,dz],Q) for k,(p,Q) in t0.items()}
    for _ in range(60): env.step(act(tg))
    print(name,"3 s: error to target (mm)",{k:np.round((d.site_xpos[i]-tg[k][0])*1e3,1).tolist() for k,i in site.items()})
