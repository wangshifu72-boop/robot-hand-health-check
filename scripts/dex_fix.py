"""DexHand021 right: which small change removes the oscillation on this MuJoCo version?"""
import mujoco, numpy as np
P="third_party/up/dexrobot_mujoco/dexrobot_mujoco/models/dexhand021_right.xml"
def test(name,edit):
    m=mujoco.MjModel.from_xml_path(P); edit(m); miss=0; osc=0; rng=np.random.default_rng(0)
    for a in range(m.nu):
        j=m.actuator_trnid[a,0]
        for f in (.25,.5,.75,1):
            d=mujoco.MjData(m); d.ctrl[a]=f*m.actuator_ctrlrange[a,1]
            while d.time<.6: mujoco.mj_step(m,d)
            miss+=abs(d.qpos[m.jnt_qposadr[j]]-d.ctrl[a])>.1*np.ptp(m.actuator_ctrlrange[a])
    for k in range(10):
        d=mujoco.MjData(m); d.ctrl[:]=m.actuator_ctrlrange[:,0]+rng.random(m.nu)*np.ptp(m.actuator_ctrlrange,axis=1)*.6
        while d.time<.6: mujoco.mj_step(m,d)
        osc+=(abs(d.qvel[[m.jnt_dofadr[j] for j in m.actuator_trnid[:,0]]])>1).sum()
    print(f"{mujoco.__version__} {name}: misses {miss}/80, oscillating with all driven {osc}/200",flush=True)
def swap(m): m.jnt_actfrclimited[:]=0; m.actuator_forcerange[:]=[-10,10]
def arm(x):
    def f(m): m.dof_armature[6 if False else 0:]+=x
    return f
def kv(x):
    def f(m): m.actuator_biasprm[:,2]=-x
    return f
def kpkv(m): m.actuator_gainprm[:,0]=20; m.actuator_biasprm[:,1]=-20; m.actuator_biasprm[:,2]=-1
for n,e in (("shipped",lambda m:None),("limit on actuator (10) instead of joint",swap),("armature 0.001",arm(.001)),("armature 0.01",arm(.01)),("kv 5",kv(5)),("kv 1",kv(1)),("kp 20 kv 1",kpkv)): test(n,e)
