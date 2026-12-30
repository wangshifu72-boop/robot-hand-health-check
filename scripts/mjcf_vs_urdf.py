"""Compare an MJCF with the URDF of the same hand, joint by joint. usage: mjcf_vs_urdf.py model.xml model.urdf [mjcf_prefix urdf_prefix]
Reports: joints only in one file, joint anchors and axes at the zero pose and at 30 random poses (after one rigid alignment),
ranges, effort limits, mass moved by each joint, inertia about each joint, and coupled (mimic) joints."""
import re, sys
import xml.etree.ElementTree as ET
import mujoco, numpy as np
sys.stdout.reconfigure(encoding="utf-8")
from collections import OrderedDict
def rpy(r, p, y):
    c, s = np.cos, np.sin
    return np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]]) @ np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]]) @ np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]])
def org(e):
    o = e.find("origin") if e is not None else None
    f = lambda k: [float(x) for x in ((o.get(k) if o is not None else None) or "0 0 0").split()]
    return np.array(f("xyz")), rpy(*f("rpy"))
def rot(a, q):
    a = a / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K
class Urdf:
    def __init__(s, path):
        r = ET.parse(path).getroot(); s.L = {l.get("name"): l for l in r.findall("link")}; s.kids = {}; s.J = OrderedDict()
        for j in r.findall("joint"):
            if j.find("parent") is None: continue
            s.kids.setdefault(j.find("parent").get("link"), []).append(j)
            if j.get("type") in ("revolute", "continuous", "prismatic"): s.J[j.get("name")] = j
        s.root = (set(s.L) - {j.find("child").get("link") for js in s.kids.values() for j in js}).pop()
    def lim(s, n):
        l = s.J[n].find("limit"); g = lambda k: float(l.get(k)) if l is not None and l.get(k) else np.nan
        return g("lower"), g("upper"), g("effort")
    def fk(s, q):
        """anchor, axis, moved mass and inertia about the axis for each joint"""
        out = {}
        def go(link, x, R):
            B = []; i = s.L[link].find("inertial")
            if i is not None and i.find("mass") is not None:
                c, Q = org(i); k = i.find("inertia"); g = lambda a: float(k.get(a) or 0) if k is not None else 0.
                I = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]]); Q = R @ Q
                B.append((float(i.find("mass").get("value")), x + R @ c, Q @ I @ Q.T))
            for j in s.kids.get(link, []):
                o, Q = org(j); y, S = x + R @ o, R @ Q; t = j.get("type")
                if t in ("revolute", "continuous", "prismatic"):
                    e = j.find("axis"); a = np.array([float(v) for v in e.get("xyz").split()]) if e is not None else np.array([1., 0, 0]); w = S @ (a / np.linalg.norm(a)); v = q.get(j.get("name"), 0.)
                    if t == "prismatic": B1 = go(j.find("child").get("link"), y + w * v, S)
                    else: B1 = go(j.find("child").get("link"), y, S @ rot(a, v))
                    out[j.get("name")] = (y, w, sum(b[0] for b in B1), sum(w @ b[2] @ w + b[0] * (np.cross(w, b[1] - y) ** 2).sum() for b in B1))
                else: B1 = go(j.find("child").get("link"), y, S)
                B += B1
            return B
        s.total = sum(b[0] for b in go(s.root, np.zeros(3), np.eye(3))); return out
def load(x):
    try: return mujoco.MjModel.from_xml_path(x)
    except ValueError as e:
        if "opening file" not in str(e): raise
    s = mujoco.MjSpec.from_file(x); bad = []  # mesh files missing: drop the meshes, keep declared inertias
    for b in s.bodies:
        g = [g for g in b.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH]
        if g and not b.explicitinertial and b.name != "world": bad.append(b.name)
        for k in g: s.delete(k)
        if g and not b.explicitinertial and b.name != "world": b.mass, b.inertia, b.explicitinertial = 1e-9, [1e-12] * 3, 1
    for k in list(s.meshes): s.delete(k)
    for k in list(s.excludes) + list(s.pairs): s.delete(k)
    print("  (meshes missing; bodies without declared inertia: %s)" % bad); return s.compile()
def mj(m, q):
    d = mujoco.MjData(m)
    for n, v in q.items(): d.qpos[m.joint(n).qposadr[0]] = v
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); out = {}
    for j in range(m.njnt):
        if m.jnt_type[j] < 2: continue
        b = m.jnt_bodyid[j]; y, w = d.xanchor[j].copy(), d.xaxis[j].copy(); M = I = 0
        for k in range(b, m.nbody):
            p = k
            while p > b: p = m.body_parentid[p]
            if p != b: continue
            Q = d.ximat[k].reshape(3, 3); M += m.body_mass[k]; I += w @ (Q * m.body_inertia[k]) @ Q.T @ w + m.body_mass[k] * (np.cross(w, d.xipos[k] - y) ** 2).sum()
        out[m.joint(j).name] = (y, w, M, I)
    return out
def compare(x, u, px="", pu="", show=6, names=None):
    m = load(x); U = Urdf(u); norm = lambda s, p: re.sub(r"^(robot0:|rh_|lh_)", "", s.removeprefix(p)).lower()
    A = {norm(m.joint(j).name, px): m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] >= 2}; B = {norm(n, pu): n for n in U.J}
    if names: B = {k.lower(): v for k, v in names.items() if v in U.J}  # MJCF joint -> URDF joint
    C = [k for k in A if k in B]; print(f"\n## {x} | {u}\n  joints {len(A)} / {len(B)}, matched {len(C)}", "" if len(C) == len(A) == len(B) else f"only mjcf {[A[k] for k in A if k not in B][:8]} only urdf {[B[k] for k in B if k not in A][:8]}")
    if len(C) < 3: return
    def both(q): 
        a, b = mj(m, {A[k]: q[k] for k in C}), U.fk({B[k]: q[k] for k in C}); return [a[A[k]] for k in C], [b[B[k]] for k in C]
    a, b = both({k: 0. for k in C}); P, Q = (np.array([v[0] for v in z]) for z in (a, b)); WA, WB = (np.array([v[1] for v in z]) for z in (a, b))
    p0, q0 = P.mean(0), Q.mean(0); H = (Q - q0).T @ (P - p0) + 1e-3 * WB.T @ WA; X, _, Y = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Y.T @ X.T))]); R = Y.T @ D @ X.T
    err = lambda a, b: (np.array([np.linalg.norm(v[0] - (R @ (w[0] - q0) + p0)) for v, w in zip(a, b)]) * 1e3, np.array([np.degrees(np.arccos(np.clip(v[1] @ (R @ w[1]), -1, 1))) for v, w in zip(a, b)]))
    e, f = err(a, b); g = np.random.default_rng(0); e1, f1 = e.copy(), f.copy()
    for _ in range(30):
        s, t = err(*both({k: g.uniform(*np.nan_to_num(m.joint(A[k]).range if m.jnt_limited[m.joint(A[k]).id] else (-.5, .5))) for k in C})); e1, f1 = np.maximum(e1, s), np.maximum(f1, t)
    print(f"  anchors: zero pose max {e.max():.2f} mm, random poses {e1.max():.2f} mm; axes: zero {f.max():.1f} deg, random {f1.max():.1f} deg")
    for i in np.argsort(-e1)[:show]:
        if e1[i] > .5: print(f"    {C[i]}: anchor off {e[i]:.2f} / {e1[i]:.2f} mm")
    for i in np.argsort(-f)[:show]:
        if f[i] > 1: print(f"    {C[i]}: axis off {f[i]:.1f} deg")
    print(f"  mass: mjcf {m.body_mass.sum():.4f}, urdf {U.total:.4f}"); act = {}
    for i in range(m.nu):
        if m.actuator_trntype[i] == 0: act[m.actuator_trnid[i, 0]] = i
    bad = []
    for k, va, vb in zip(C, a, b):
        j = m.joint(A[k]).id; lo, hi, ef = U.lim(B[k]); r = m.jnt_range[j] if m.jnt_limited[j] else (np.nan, np.nan); w = []
        if not np.allclose(r, (lo, hi), atol=.01, equal_nan=True): w.append(f"range {np.round(r, 3)} vs [{lo:.3f} {hi:.3f}]")
        if abs(va[2] - vb[2]) > .03 * max(va[2], vb[2]) + 1e-6: w.append(f"moved mass {va[2]*1e3:.2f} vs {vb[2]*1e3:.2f} g")
        if max(va[3], vb[3]) > 1.15 * min(va[3], vb[3]): w.append(f"inertia {va[3]:.2e} vs {vb[3]:.2e}")
        F = [abs(m.jnt_actfrcrange[j]).max()] if m.jnt_actfrclimited[j] else []
        if j in act and m.actuator_forcelimited[act[j]]: F.append(abs(m.actuator_forcerange[act[j]]).max() * abs(m.actuator_gear[act[j], 0]))
        if F and ef == ef and abs(min(F) - ef) > .05 * max(min(F), ef): w.append(f"force {min(F):.3g} vs effort {ef:.3g}")
        if j in act:
            c = m.actuator_ctrlrange[act[j]]
            if m.actuator_ctrllimited[act[j]] and m.actuator_biastype[act[j]] == 1 and m.jnt_limited[j] and not np.allclose(c / m.actuator_gear[act[j], 0], r, atol=.02): w.append(f"ctrlrange {np.round(c, 3)} vs joint range {np.round(r, 3)}")
        if w: bad.append(k + ": " + "; ".join(w))
    print(f"  joints that differ: {len(bad)}"); [print("   ", w) for w in bad[:24]]
    eq = {m.joint(m.eq_obj1id[i]).name: (m.joint(m.eq_obj2id[i]).name, np.round(m.eq_data[i, :5], 4).tolist()) for i in range(m.neq) if m.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT and m.eq_obj2id[i] >= 0}
    mi = {n: (j.find("mimic").get("joint"), float(j.find("mimic").get("offset") or 0), float(j.find("mimic").get("multiplier") or 1)) for n, j in U.J.items() if j.find("mimic") is not None}
    if eq or mi:
        E = {norm(k, px): (norm(v[0], px), v[1]) for k, v in eq.items()}; N = {norm(k, pu): (norm(v[0], pu), v[1:]) for k, v in mi.items()}
        z = [f"{k}: {E.get(k)} vs {N.get(k)}" for k in sorted(set(E) | set(N)) if k not in E or k not in N or E[k][0] != N[k][0] or abs(E[k][1][0] - N[k][1][0]) > .01 or abs(E[k][1][1] - N[k][1][1]) > .01 or any(abs(v) > 1e-6 for v in E[k][1][2:])]
        print(f"  coupled joints: mjcf {len(E)}, urdf {len(N)}, differ {len(z)}"); [print("    " + v) for v in z[:12]]
if __name__ == "__main__": compare(*sys.argv[1:])
