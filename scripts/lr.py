"""Compare left and right models of the same hand. usage: lr.py left.xml right.xml leftprefix rightprefix"""
import re, sys
import mujoco, numpy as np
O = mujoco.mjtObj
L, R = (mujoco.MjModel.from_xml_path(p) for p in sys.argv[1:3])
lp, rp = sys.argv[3:5]
strip = lambda n: re.sub(rf"^({lp}|{rp})", "", n or "")
names = lambda m, t, n: {strip(mujoco.mj_id2name(m, t, i)): i for i in range(n)}
def cmp(tag, a, b, tol=1e-3):
    a, b = np.atleast_1d(a).astype(float), np.atleast_1d(b).astype(float)
    if not np.allclose(a, b, rtol=tol, atol=1e-9): print("  DIFF", tag, "L", np.round(a, 7), "R", np.round(b, 7))
bl, br = names(L, O.mjOBJ_BODY, L.nbody), names(R, O.mjOBJ_BODY, R.nbody)
jl, jr = names(L, O.mjOBJ_JOINT, L.njnt), names(R, O.mjOBJ_JOINT, R.njnt)
al, ar = names(L, O.mjOBJ_ACTUATOR, L.nu), names(R, O.mjOBJ_ACTUATOR, R.nu)
for t, a, b in (("body", bl, br), ("joint", jl, jr), ("actuator", al, ar)):
    if set(a) ^ set(b): print("  names differ", t, "only L", set(a) - set(b), "only R", set(b) - set(a))
cmp("option", [L.opt.timestep, L.opt.impratio, L.opt.integrator, L.opt.cone], [R.opt.timestep, R.opt.impratio, R.opt.integrator, R.opt.cone])
print("  nexclude", L.nexclude, R.nexclude, "ngeom", L.ngeom, R.ngeom, "mass", L.body_mass.sum(), R.body_mass.sum())
for n in bl.keys() & br.keys():
    cmp("mass " + n, L.body_mass[bl[n]], R.body_mass[br[n]]); cmp("inertia " + n, np.sort(L.body_inertia[bl[n]]), np.sort(R.body_inertia[br[n]]), 5e-3)
    cmp("com dist " + n, np.linalg.norm(L.body_ipos[bl[n]]), np.linalg.norm(R.body_ipos[br[n]]), 1e-2)
sign = {}
for n in jl.keys() & jr.keys():
    a, b = jl[n], jr[n]; ra, rb = L.jnt_range[a], R.jnt_range[b]
    if np.allclose(ra, rb, atol=1e-3): sign[n] = 1
    elif np.allclose(ra, -rb[::-1], atol=1e-3): sign[n] = -1
    else: print("  DIFF range", n, "L", ra, "R", rb); sign[n] = 1
    for f in ("dof_damping", "dof_armature", "dof_frictionloss"): cmp(f + " " + n, getattr(L, f)[L.jnt_dofadr[a]], getattr(R, f)[R.jnt_dofadr[b]])
for n in al.keys() & ar.keys():
    a, b = al[n], ar[n]
    cmp("gain " + n, L.actuator_gainprm[a][:3], R.actuator_gainprm[b][:3]); cmp("bias " + n, L.actuator_biasprm[a][:3], R.actuator_biasprm[b][:3])
    cmp("|forcerange| " + n, np.sort(abs(L.actuator_forcerange[a])), np.sort(abs(R.actuator_forcerange[b])))
    cmp("ctrl width " + n, np.ptp(L.actuator_ctrlrange[a]), np.ptp(R.actuator_ctrlrange[b]))
# mirrored kinematics: distances between all body centres of mass must match
com = sorted((bl.keys() & br.keys()) - set(sys.argv[5:]) - {'world'})  # extra args: bodies whose frame origin is only a convention
il, ir = [bl[n] for n in com], [br[n] for n in com]
def D(m, d, idx):
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); x = d.xipos[idx]
    x = np.vstack([x, x + 0.05 * d.xmat[idx].reshape(-1, 3, 3)[:, :, 2] * 0]); return np.linalg.norm(x[:, None] - x[None], axis=-1)
dl, dr = mujoco.MjData(L), mujoco.MjData(R)
print("  zero-pose distance mismatch max %.2f mm" % (1000 * abs(D(L, dl, il) - D(R, dr, ir)).max()))
rng = np.random.default_rng(0)
for n in sorted(jl.keys() & jr.keys()):
    res = {}
    for s in (1, -1):
        e = []
        for _ in range(6):
            q0 = {k: rng.uniform(*L.jnt_range[jl[k]]) * 0 for k in sign}
            dl.qpos[:] = 0; dr.qpos[:] = 0
            v = rng.uniform(*L.jnt_range[jl[n]])
            dl.qpos[L.jnt_qposadr[jl[n]]] = v; dr.qpos[R.jnt_qposadr[jr[n]]] = s * v
            e.append(abs(D(L, dl, il) - D(R, dr, ir)).max())
        res[s] = 1000 * max(e)
    if res[sign[n]] > 1.0: print(f"  KIN {n}: mismatch {res[sign[n]]:.1f} mm with the sign the ranges imply ({sign[n]:+d}); other sign {res[-sign[n]]:.1f} mm; L range {L.jnt_range[jl[n]]} R range {R.jnt_range[jr[n]]}")
