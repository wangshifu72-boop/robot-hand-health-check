"""DexHand021: share of joints that fail to reach a constant in-range target (error > 10% of range), by dt and target."""
import mujoco, numpy as np, sys
side=sys.argv[1]
m=mujoco.MjModel.from_xml_path(f"third_party/up/dexrobot_mujoco/dexrobot_mujoco/models/dexhand021_{side}.xml")
rng=np.random.default_rng(0)
for dt in (.0005,.001,.002):
    m.opt.timestep=dt; bad=[]; osc=0; N=0
    for a in range(m.nu):
        j=m.actuator_trnid[a,0]; lo,hi=m.actuator_ctrlrange[a]
        for f in (.25,.5,.75,1):
            d=mujoco.MjData(m); d.ctrl[a]=lo+f*(hi-lo) if lo>=0 else f*hi
            for _ in range(int(.8/dt)): mujoco.mj_step(m,d)
            N+=1
            if abs(d.qpos[m.jnt_qposadr[j]]-d.ctrl[a])>.1*(hi-lo): bad.append((m.actuator(a).name[8:],f)); osc+=abs(d.qvel[m.jnt_dofadr[j]])>1
    # all joints together, random targets
    allbad=0
    for k in range(10):
        d=mujoco.MjData(m); d.ctrl[:]=m.actuator_ctrlrange[:,0]+rng.random(m.nu)*np.ptp(m.actuator_ctrlrange,axis=1)*.6
        for _ in range(int(.8/dt)): mujoco.mj_step(m,d)
        v=abs(d.qvel[[m.jnt_dofadr[j] for j in m.actuator_trnid[:,0]]]); allbad+=(v>1).sum()
    print(mujoco.__version__,side,"dt",dt,f"single-joint misses {len(bad)}/{N}, of them oscillating {osc}; oscillating joints with all 20 driven {allbad}/200",sorted({b[0] for b in bad}))
