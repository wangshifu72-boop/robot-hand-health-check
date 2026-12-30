"""Check one hand model. usage: python scan.py model.xml [out.json]

Only the things existing checkers do not do:
  rest       contacts at the start pose, as shipped and after fixing the base (all joints above the palm removed)
  travel     each actuator driven to both ends of its ctrlrange, contacts on / off, gravity off
  limits     overshoot past the joint limit under the actuator's own largest force
  hold       drift over 2 s holding the start pose, gravity on; random in-range targets for 2 s
"""
import json
import sys

import mujoco
import numpy as np

O = mujoco.mjtObj
CON, ACT = mujoco.mjtDisableBit.mjDSBL_CONTACT, mujoco.mjtDisableBit.mjDSBL_ACTUATION


def nm(m, t, i):
    return mujoco.mj_id2name(m, t, int(i)) or f"#{int(i)}"


def has_joint(b):
    return len(b.joints) > 0 or any(has_joint(c) for c in b.bodies)


def rm(s, e):
    s.delete(e) if hasattr(s, "delete") else e.delete()  # MuJoCo < 3.3.3 has element.delete()


def fix_base(path, exclude=()):
    """Remove every joint from the root down to the palm (= first body with 2+ jointed children)."""
    s = mujoco.MjSpec.from_file(path)
    removed, b = [], s.worldbody
    while True:
        kids = [c for c in b.bodies if has_joint(c)]
        if len(kids) != 1:
            break
        b = kids[0]
        if len([c for c in b.bodies if has_joint(c)]) == 0:
            break
        for j in list(b.joints):
            removed.append(j.name)
    for a in list(s.actuators):
        if a.target in removed:
            rm(s, a)
    for k in list(s.keys):
        rm(s, k)
    for x in list(s.sensors):
        if x.objname in removed:
            rm(s, x)
    if removed:  # fixed tendons that wrap a removed joint (Gymnasium-Robotics Shadow wrist)
        for t in list(s.tendons):
            if any(getattr(getattr(w, "target", None), "name", None) in removed for w in getattr(t, "path", [])):
                rm(s, t)
    for j in list(s.joints):
        if j.name in removed:
            rm(s, j)
    for x, y in exclude:
        s.add_exclude(bodyname1=x, bodyname2=y)
    return (s.compile(), removed, b.name) if removed else (None, [], b.name)


def start(m):
    d = mujoco.MjData(m)
    if m.nkey:
        mujoco.mj_resetDataKeyframe(m, d, 0)
    else:
        for j in range(m.njnt):
            if m.jnt_limited[j] and m.jnt_type[j] >= 2:
                a = m.jnt_qposadr[j]
                d.qpos[a] = np.clip(d.qpos[a], *m.jnt_range[j])
    mujoco.mj_forward(m, d)
    if not m.nkey:
        for u in range(m.nu):  # hold the present length
            lo, hi = m.actuator_ctrlrange[u] if m.actuator_ctrllimited[u] else (-1e9, 1e9)
            d.ctrl[u] = np.clip(d.actuator_length[u], lo, hi) if m.actuator_biastype[u] or m.actuator_plugin[u] >= 0 else 0
    mujoco.mj_forward(m, d)
    return d


def pairs(m, d, tol=0.0):
    out = {}
    for c in d.contact:
        if c.dist < tol:
            k = " | ".join(sorted(nm(m, O.mjOBJ_BODY, m.geom_bodyid[g]) for g in c.geom))
            out[k] = round(min(out.get(k, 0), 1000 * c.dist), 3)
    return out


def joints_of(m, d, u):
    mom = np.zeros((m.nu, m.nv))
    mujoco.mju_sparse2dense(mom, d.actuator_moment, d.moment_rownnz, d.moment_rowadr, d.moment_colind)
    return [int(m.dof_jntid[v]) for v in np.flatnonzero(abs(mom[u]) > 1e-9)]


def travel(m, u, target, contact, T=2.0):
    keep = m.opt.disableflags
    if not contact:
        m.opt.disableflags |= CON
    d = start(m)
    d.ctrl[u] = target
    js = joints_of(m, d, u)
    while d.time < T:
        mujoco.mj_step(m, d)
    m.opt.disableflags = keep
    return {nm(m, O.mjOBJ_JOINT, j): float(d.qpos[m.jnt_qposadr[j]]) for j in js}, float(d.actuator_length[u]), pairs(m, d), float(d.actuator_force[u])


def scan(m):
    r = {}
    g = m.opt.gravity.copy()
    d = start(m)
    r["rest"] = pairs(m, d)
    r["mass"] = round(float(m.body_mass.sum()), 5)
    # hold and random
    q0 = d.qpos.copy()
    while d.time < 2:
        mujoco.mj_step(m, d)
    r["hold_drift"] = round(float(abs(d.qpos - q0).max()), 4)
    r["hold_joint"] = nm(m, O.mjOBJ_JOINT, int(np.argmax(abs(d.qpos - q0)))) if m.nq == m.njnt else ""
    rng, peak = np.random.default_rng(0), 0.0
    d = start(m)
    for k in range(8):
        if m.nu:
            lo, hi = m.actuator_ctrlrange.T
            d.ctrl[:] = np.where(m.actuator_ctrllimited, rng.uniform(lo, np.maximum(hi, lo + 1e-9)), 0)
        t = d.time + 0.5
        while d.time < t:
            mujoco.mj_step(m, d)
        peak = max(peak, float(abs(d.qvel).max()))
    r["random_peak_qvel"] = round(peak, 1)
    r["warnings"] = {mujoco.mjtWarning(i).name: int(w.number) for i, w in enumerate(d.warning) if w.number}
    # travel
    m.opt.gravity[:] = 0
    r["travel"] = []
    for u in range(m.nu):
        if not m.actuator_ctrllimited[u]:
            r["travel"].append(dict(act=nm(m, O.mjOBJ_ACTUATOR, u), note="no ctrlrange"))
            continue
        for side in (0, 1):
            t = float(m.actuator_ctrlrange[u][side])
            a, la, pa, fa = travel(m, u, t, True)
            b, lb, _, fb = travel(m, u, t, False)
            r["travel"].append(dict(act=nm(m, O.mjOBJ_ACTUATOR, u), side="lo hi".split()[side], target=round(t, 4),
                                    len_on=round(la, 4), len_off=round(lb, 4), force_on=round(fa, 3), force_off=round(fb, 3),
                                    q_on={k: round(v, 3) for k, v in a.items()}, q_off={k: round(v, 3) for k, v in b.items()}, pairs=pa))
    # limits
    r["limits"] = {}
    base = m.opt.disableflags
    m.opt.disableflags |= CON | ACT
    for u in range(m.nu):
        d = start(m)
        js = joints_of(m, d, u)
        if m.actuator_trntype[u] != 0 or len(js) != 1:
            continue
        j = js[0]
        if not m.jnt_limited[j]:
            r["limits"][nm(m, O.mjOBJ_JOINT, j)] = "no limit"
            continue
        gear = m.actuator_gear[u][0]
        if m.actuator_forcelimited[u]:
            F, src = float(abs(m.actuator_forcerange[u]).max()), "forcerange"
        elif m.jnt_actfrclimited[j]:
            F, src = float(abs(m.jnt_actfrcrange[j]).max()), "actuatorfrcrange"
        else:
            F, src = float(m.actuator_gainprm[u][0] * np.ptp(m.actuator_ctrlrange[u])), "kp*range (no force limit)"
        F *= abs(gear)
        ov = []
        for s, lim in ((-1, m.jnt_range[j][0]), (1, m.jnt_range[j][1])):
            d = start(m)
            d.qpos[m.jnt_qposadr[j]] = lim
            d.qfrc_applied[m.jnt_dofadr[j]] = s * F
            while d.time < 1:
                mujoco.mj_step(m, d)
            ov.append(round(float(s * (d.qpos[m.jnt_qposadr[j]] - lim)), 4))
        r["limits"][nm(m, O.mjOBJ_JOINT, j)] = dict(F=round(F, 3), src=src, over_lo=ov[0], over_hi=ov[1])
    m.opt.disableflags = base
    m.opt.gravity[:] = g
    return r


if __name__ == "__main__":
    path = sys.argv[1]
    m = mujoco.MjModel.from_xml_path(path)
    out = dict(model=path, mujoco=mujoco.__version__, nbody=m.nbody, njnt=m.njnt, nu=m.nu, shipped=scan(m))
    fm, removed, palm = fix_base(path)
    out["palm"], out["removed"] = palm, removed
    if fm is not None:
        out["fixed_base"] = scan(fm)
    txt = json.dumps(out, indent=1, ensure_ascii=False)
    if len(sys.argv) > 2:
        open(sys.argv[2], "w", encoding="utf-8").write(txt)
    print("done", path, "rest", len(out["shipped"]["rest"]), "palm", palm, "removed", removed)
