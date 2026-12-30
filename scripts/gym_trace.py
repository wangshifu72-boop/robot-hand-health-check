"""Find which scan.py step diverges for the Gymnasium-Robotics Shadow reach model. usage: gym_trace.py [-v]
Third variant: wrist removed, and contact between the bodies that overlap at rest excluded."""
import sys; sys.path.insert(0, "scripts")
import mujoco, numpy as np, scan
p = "third_party/up/gymrob/gymnasium_robotics/envs/assets/hand/reach.xml"
def run(m, u, t, con, T=2.0, verbose=False):
    keep = m.opt.disableflags
    if not con: m.opt.disableflags |= scan.CON
    d = scan.start(m)
    if u is not None: d.ctrl[u] = t
    pk = 0; H = []; pr = set()
    while d.time < T:
        mujoco.mj_step(m, d); i = int(abs(d.qvel).argmax()); v = float(abs(d.qvel[i])); pk = max(pk, v)
        H.append((round(d.time, 3), m.joint(m.dof_jntid[i]).name, round(v, 1), d.ncon, int(np.max(d.solver_niter))))
        if any(w.number for w in d.warning): break
    m.opt.disableflags = keep
    return pk, any(w.number for w in d.warning), H
fm, removed, palm = scan.fix_base(p)
d0 = mujoco.MjData(fm); mujoco.mj_forward(fm, d0); P = {tuple(sorted(fm.body(fm.geom_bodyid[g]).name for g in c.geom)) for c in d0.contact if c.dist < 0}
print(mujoco.__version__, "overlap at rest", P)
for tag, m in (("shipped", mujoco.MjModel.from_xml_path(p)), ("fixed", fm), ("fixed+exclude", scan.fix_base(p, P)[0])):
    R = []
    for g in (1, 0):
        if not g: m.opt.gravity[:] = 0
        cases = [(None, 0, True)] if g else [(u, float(m.actuator_ctrlrange[u][s]), c) for u in range(m.nu) for s in (0, 1) for c in (True, False)]
        for u, t, c in cases:
            pk, bad, H = run(m, u, t, c); R.append((pk, bad, "hold" if u is None else m.actuator(u).name, round(t, 3), "contact" if c else "no contact", H))
    R.sort(key=lambda r: -r[0]); print(mujoco.__version__, tag, "removed", removed if tag != "shipped" else "", "bad", sum(r[1] for r in R), "of", len(R))
    for r in R[:4]: print("   peak %.1f" % r[0], *r[1:5])
    for r in R:
        if r[1] and '-v' in sys.argv: print("   ", r[2:5], [h for h in r[5] if h[2] > 5][:3], r[5][-8:])
