"""Same grasps, model before / after a fix. usage: grasp.py <menagerie> <out.csv> <n per cell>

A cylinder is put in front of the open hand, the hand closes for 1 s, then the object is pulled with a force that grows
20 N/s (max 60 N) in one of six directions. hold = force when the object has moved 20 mm (0 = never grasped).
All variants see the same cylinder, the same offsets, the same finger targets and the same pull direction (paired)."""
import csv, itertools, os, sys
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.dirname(__file__))
import mujoco
import numpy as np

V = {"shadow": ["wrist shipped", "wrist geomfix", "fixed shipped", "fixed exclude", "fixed exclude+geomfix"],
     "leap": ["right shipped", "right ranges", "left shipped", "left ranges"]}
AXL, MCP = (-0.47, 2.443), (-1.20, 1.90)


def spec(root, hand, var):
    if hand == "shadow":
        from shadow_geomfix import cut_top, B
        s = mujoco.MjSpec.from_file(f"{root}/shadow_hand/right_hand.xml")
        if "geomfix" in var:
            for g in s.body("rh_palm").geoms:
                if g.type == B and g.pos[2] + g.size[2] > 0.0865 and abs(g.quat[0]) > 0.9999: cut_top(g, 0.0015)
            for g in s.body("rh_lfmetacarpal").geoms:
                if g.type == B: cut_top(g, 0.0015)
        if var.startswith("fixed"):
            for j in ("WRJ1", "WRJ2"): s.delete(s.actuator("rh_A_" + j)); s.delete(s.joint("rh_" + j))
        if "exclude" in var:
            for b in ("ffknuckle", "mfknuckle", "rfknuckle", "lfmetacarpal"): s.add_exclude(bodyname1="rh_palm", bodyname2="rh_" + b)
        return s
    side, what = var.split()
    s = mujoco.MjSpec.from_file(f"{root}/leap_hand/{side}_hand.xml")
    if what == "ranges":
        sg = 1 if side == "right" else -1
        for n, (lo, hi), g in (("th_axl", AXL, sg), ("th_mcp", MCP, 1)):
            r = [lo, hi] if g > 0 else [-hi, -lo]
            s.joint(n).range = r; s.actuator(n + "_act").ctrlrange = r
    return s


def trial(a):
    root, hand, var, seed = a[:4]; shape = a[4] if len(a) > 4 else "cylinder"
    rng = np.random.default_rng(seed)
    rad, off = rng.uniform(*((0.018, 0.027) if hand == 'shadow' else (0.020, 0.036))), rng.uniform(-0.008, 0.008, 3)
    close, spread, k = rng.uniform(0.85, 1.0), rng.uniform(-1, 1, 4), rng.integers(6); lf5 = rng.uniform(0, 0.6)
    s = spec(root, hand, var)
    o = s.worldbody.add_body(name="obj"); o.add_freejoint()
    G = mujoco.mjtGeom
    if shape == "sphere": rad *= 1.25  # a ball touches fewer links, so it is a little larger
    ty, size = {"cylinder": (G.mjGEOM_CYLINDER, [rad, 0.07, 0]), "sphere": (G.mjGEOM_SPHERE, [rad, 0, 0]), "box": (G.mjGEOM_BOX, [rad, rad, 0.05])}[shape]
    o.add_geom(type=ty, size=size, mass=0.1, friction=[0.7, 0.005, 0.0001])
    m = s.compile(); m.opt.gravity[:] = 0; d = mujoco.MjData(m)
    if hand == "shadow":
        A, C, palm = "rh_ffknuckle", "rh_rfknuckle", "rh_palm"; tip = "rh_mfmiddle"
        tgt = {"rh_A_THJ5": 0.6, "rh_A_THJ4": 1.1, "rh_A_THJ3": 0, "rh_A_THJ2": 0.4, "rh_A_THJ1": 0.8, "rh_A_LFJ5": lf5}
        for i, f in enumerate(("FF", "MF", "RF", "LF")): tgt |= {f"rh_A_{f}J3": 1.5708 * close, f"rh_A_{f}J0": 2.2 * close, f"rh_A_{f}J4": 0.10 * spread[i]}
        openq = {"rh_THJ4": 1.1, "rh_THJ5": 0.3}; d0 = 0.045
    else:
        A, C, palm = "if_px", "rf_px", "palm"; tip = "mf_md"
        sg = 1 if var.startswith("right") else -1  # th_axl is mirrored: positive flexes the right thumb, negative the left
        ax = 1 if sg > 0 or m.joint("th_axl").axis[2] > 0 or (len(a) > 5 and a[5]) else -1  # the patched left hand uses the right hand's sign; a[5]: send the right hand's command anyway
        tgt = {"th_cmc_act": 1.4, "th_axl_act": ax * 0.9 * close, "th_mcp_act": 0.7 * close, "th_ipl_act": 0.9 * close}
        for i, f in enumerate(("if", "mf", "rf")): tgt |= {f + "_mcp_act": 1.5 * close, f + "_pip_act": 1.1 * close, f + "_dip_act": 0.8 * close, f + "_rot_act": 0.05 * spread[i] * sg}
        openq = {"th_cmc": 1.4}; d0 = 0.05
    for j, v in openq.items(): d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    # frame: e1 across the knuckles, e2 along the open middle finger, e3 towards the side the fingers flex to
    a0, c0, t0 = (d.xpos[m.body(b).id].copy() for b in (A, C, tip))
    e1 = (c0 - a0) / np.linalg.norm(c0 - a0); e2 = t0 - (a0 + c0) / 2; e2 -= e1 * (e2 @ e1); e2 /= np.linalg.norm(e2)
    q = d.qpos.copy(); f = "rh_MFJ3" if hand == "shadow" else "mf_mcp"; d.qpos[m.joint(f).qposadr[0]] = 0.8; mujoco.mj_kinematics(m, d)
    w = d.xpos[m.body("rh_mfdistal" if hand == "shadow" else "mf_ds").id] - (a0 + c0) / 2; e3 = w - e1 * (w @ e1) - e2 * (w @ e2); e3 /= np.linalg.norm(e3)
    d.qpos[:] = q
    R = np.column_stack([e2, np.cross(e1, e2), e1]); quat = np.zeros(4); mujoco.mju_mat2Quat(quat, R.flatten())
    adr = m.joint(m.body("obj").jntadr[0]).qposadr[0]; obj = m.body("obj").id
    for h in np.arange(0.012, 0.10, 0.002):  # first clearance from the palm side
        d.qpos[adr:adr + 3] = (a0 + c0) / 2 + e2 * (-0.005 + off[0]) + e1 * off[1] + e3 * (rad + h + abs(off[2]))
        d.qpos[adr + 3:adr + 7] = quat; mujoco.mj_forward(m, d)
        if not any(obj in m.geom_bodyid[c.geom] for c in d.contact): break
    for n, v in tgt.items(): u = m.actuator(n).id; d.ctrl[u] = np.clip(v, *m.actuator_ctrlrange[u])
    while d.time < 1.0: mujoco.mj_step(m, d)
    con = {int(m.geom_bodyid[g]) for c in d.contact for g in c.geom if obj in m.geom_bodyid[c.geom]} - {obj}
    x0 = d.xpos[obj].copy(); far = np.linalg.norm(x0 - (a0 + c0) / 2) > 0.13
    hold = 0.0
    if len(con) >= 2 and not far:
        D = [e1, -e1, e2, -e2, e3, -e3][k]; t0 = d.time; hold = 60.0
        while d.time - t0 < 3:
            F = 20 * (d.time - t0); d.xfrc_applied[obj, :3] = F * D; mujoco.mj_step(m, d)
            if np.linalg.norm(d.xpos[obj] - x0) > 0.02: hold = F; break
    th = "rh_th" if hand == "shadow" else "th_"
    return [hand, var, seed, round(rad, 4), "+x -x +tip -tip +away -away".split()[k], len(con), int(any(m.body(b).name.startswith(th) for b in con)), round(hold, 2), mujoco.__version__]


if __name__ == "__main__":
    root, out, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
    jobs = [(root, h, v, s) for h in V for v in V[h] for s in range(n)]
    with ProcessPoolExecutor(16) as ex: rows = list(ex.map(trial, jobs, chunksize=4))
    w = csv.writer(open(out, "w", newline="", encoding="utf-8")); w.writerow("hand variant seed radius direction n_links thumb_touch hold_N mujoco".split()); w.writerows(rows)
    A = {}
    for r in rows: A.setdefault((r[0], r[1]), []).append((r[7], r[6]))
    for key, x in A.items():
        x = np.array(x, float); print(key, f"n {len(x)}  thumb touches {x[:,1].mean():.0%}  no grasp {np.mean(x[:,0]==0):.0%}  hold median {np.median(x[:,0]):.1f} N  mean {x[:,0].mean():.1f} N")
    rng = np.random.default_rng(0)
    for a, b in (("wrist shipped", "wrist geomfix"), ("fixed exclude", "fixed shipped"), ("fixed exclude", "fixed exclude+geomfix"), ("right shipped", "right ranges"), ("left shipped", "left ranges"), ("right shipped", "left shipped"), ("right ranges", "left ranges")):
        h = "shadow" if "wrist" in a or "fixed" in a else "leap"; dd = np.array(A[h, b])[:, 0] - np.array(A[h, a])[:, 0]
        bs = rng.choice(dd, (4000, len(dd))).mean(1); print(f"{b} minus {a}: mean {dd.mean():+.2f} N, 95% CI [{np.quantile(bs,.025):+.2f}, {np.quantile(bs,.975):+.2f}], median |diff| {np.median(abs(dd)):.2f}")
