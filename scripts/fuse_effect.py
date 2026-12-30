"""Size of the wrong merge in use: gravity torque at each joint, published MJCF against the same file with the URDF's merged inertials.
usage: fuse_effect.py model.xml model.urdf good.json   (good.json from fuse_dump.py, MuJoCo 3.14 or newer, same urdf path)"""
import sys, contextlib, io, pathlib, importlib.util, numpy as np, mujoco
sp=importlib.util.spec_from_file_location("mu",pathlib.Path(__file__).with_name("mjcf_vs_urdf.py")); mu=importlib.util.module_from_spec(sp); sp.loader.exec_module(mu)
import xml.etree.ElementTree as ET, re, json
with contextlib.redirect_stdout(io.StringIO()): m=mu.load(sys.argv[1]); g=mu.load(sys.argv[1])
good=json.load(open(sys.argv[3],encoding="utf-8")); u=good[sys.argv[2]]
for b in range(1,g.nbody):
    n=g.body(b).name
    if n in u and abs(u[n][0]-g.body_mass[b])<.003*g.body_mass[b]: g.body_ipos[b]=u[n][1]; g.body_iquat[b]=u[n][2]; g.body_inertia[b]=u[n][3]
rng=np.random.default_rng(0); D=mujoco.MjData(m); E=mujoco.MjData(g); mujoco.mj_setConst(m,D); mujoco.mj_setConst(g,E); w=np.zeros(m.nv); t=np.zeros(m.nv); k=np.zeros(m.nv)
for _ in range(500):
    q=m.qpos0.copy()
    for j in range(m.njnt):
        if m.jnt_type[j]>=2: lo,hi=m.jnt_range[j]; q[m.jnt_qposadr[j]]=rng.uniform(lo,hi)
    for M,d in ((m,D),(g,E)): d.qpos[:]=q; d.qvel[:]=0; mujoco.mj_forward(M,d)
    w=np.maximum(w,abs(D.qfrc_bias-E.qfrc_bias)); t=np.maximum(t,abs(E.qfrc_bias)); k+=1
print(sys.argv[1].split("~")[-1])
for j in range(m.njnt):
    a=m.jnt_dofadr[j]
    if m.jnt_type[j]>=2 and w[a]>.03: print(f"  {m.joint(j).name}: gravity torque error up to {w[a]:.3f} N m, correct value up to {t[a]:.3f}, limit {m.jnt_actfrcrange[j][1]:.0f}")
