"""Exclude exactly the body pairs that overlap at the zero pose; compare before / after.
usage: exclude_test.py model.xml [--fix-base]   (kp test drive: 1 N.m per joint, gravity off)"""
import sys; sys.path.insert(0, __file__.rsplit("scripts", 1)[0] + "scripts")
import mujoco, numpy as np
path = sys.argv[1]; fix = "--fix-base" in sys.argv
import scan
def make(ex):
    s = mujoco.MjSpec.from_file(path)
    if fix:
        _, removed, palm = scan.fix_base(path)
        for a in list(s.actuators):
            if a.target in removed: s.delete(a)
        for k in list(s.keys): s.delete(k)
        for j in list(s.joints):
            if j.name in removed: s.delete(j)
    for a, b in ex: s.add_exclude(bodyname1=a, bodyname2=b)
    m = s.compile(); m.opt.gravity[:] = 0; return m
def rest(m):
    d = mujoco.MjData(m); mujoco.mj_forward(m, d); P = {}
    for c in d.contact:
        if c.dist < 0:
            k = tuple(sorted(m.body(m.geom_bodyid[g]).name for g in c.geom)); P[k] = min(P.get(k, 0), 1000 * c.dist)
    return P
def push(m, T=0.5):
    out = {}
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ACTUATION
    for j in range(m.njnt):
        if m.jnt_type[j] < 2 or np.ptp(m.jnt_range[j]) < .05: continue
        r = []
        for s in (-1, 1):
            d = mujoco.MjData(m); d.qfrc_applied[m.jnt_dofadr[j]] = s * 1.0
            while d.time < T: mujoco.mj_step(m, d)
            r.append(d.qpos[m.jnt_qposadr[j]])
        out[m.joint(j).name] = np.clip(r, *m.jnt_range[j])
    return out
a = make([]); P = rest(a); b = make(list(P))
print(path, "fixed base" if fix else "as shipped", "| overlapping pairs:", {k: round(v, 1) for k, v in P.items()}, "| after excludes:", rest(b))
A, B = push(a), push(b)
for j in A:
    r = np.ptp(a.joint(j).range); x, y = np.ptp(A[j]) / r, np.ptp(B[j]) / r
    if y - x > .1: print(f"   {j}: share of range reached with 1 N.m  {x:.0%} -> {y:.0%}")
def drift(m):
    d = mujoco.MjData(m); q = d.qpos.copy()
    while d.time < 2: mujoco.mj_step(m, d)
    return abs(d.qpos - q).max()
print("   free drift after 2 s without gravity (rad): %.3f -> %.3f" % (drift(a), drift(b)))
