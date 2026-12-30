"""Text edit of the 13 Tesollo MJCFs: palm geoms into a named body with the URDF inertia, exclude pairs that overlap at the zero pose, joing_ -> joint_.
usage: tesollo_fix.py <repo with meshes> <folder with original text files> <out folder>   Then checks each result."""
import glob, os, re, sys
import xml.etree.ElementTree as ET
import mujoco, numpy as np
root, src, out = sys.argv[1:]
def model(text, near):
    text = re.sub(r'meshdir="[^"]*"', lambda k: 'meshdir="%s"' % os.path.relpath(os.path.join(near, k[0][9:-1])).replace("\\", "/"), text)
    return mujoco.MjModel.from_xml_string(text)
def rpy(r, p, y):
    c, s = np.cos, np.sin
    return np.array([[c(y), -s(y), 0], [s(y), c(y), 0], [0, 0, 1]]) @ np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]]) @ np.array([[1, 0, 0], [0, c(r), -s(r)], [0, s(r), c(r)]])
def org(e):
    o = e.find("origin") if e is not None else None
    f = lambda k: np.array([float(x) for x in ((o.get(k) if o is not None else None) or "0 0 0").split()])
    return f("xyz"), rpy(*f("rpy"))
def palm_inertia(urdf):
    """Mass, centre and inertia of the links fixed to the root, and where each moving child of them sits, in the root frame."""
    r = ET.parse(urdf).getroot(); L = {l.get("name"): l for l in r.findall("link")}; J = r.findall("joint")
    root = (set(L) - {j.find("child").get("link") for j in J}).pop(); todo = [(root, np.zeros(3), np.eye(3))]; parts = []; kids = {}
    while todo:
        n, x, R = todo.pop(); i = L[n].find("inertial")
        if i is not None:
            c, Q = org(i); k = i.find("inertia"); g = lambda a: float(k.get(a)) if k is not None else 0.0  # l_dg_mount has a mass only: point mass
            I = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]]); Q = R @ Q
            parts.append((n, float(i.find("mass").get("value")), x + R @ c, Q @ I @ Q.T))
        for j in J:
            if j.find("parent").get("link") != n: continue
            o, Q = org(j); c = j.find("child").get("link")
            if j.get("type") == "fixed": todo.append((c, x + R @ o, R @ Q))
            else: kids[c] = x + R @ o
    M = sum(p[1] for p in parts); com = sum(p[1] * p[2] for p in parts) / M
    I = sum(p[3] + p[1] * ((p[2] - com) @ (p[2] - com) * np.eye(3) - np.outer(p[2] - com, p[2] - com)) for p in parts)
    return M, com, I, kids, [p[0] for p in parts]
def pairs(m):
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    return {tuple(m.body(m.geom_bodyid[g]).name for g in c.geom) for c in d.contact}
def drift(m):
    m.opt.gravity[:] = 0; d = mujoco.MjData(m); q = d.qpos.copy()
    while d.time < 2: mujoco.mj_step(m, d)
    return abs(d.qpos - q).max()
for f in sorted(glob.glob(src + "/*/*.xml")):
    rel = os.path.relpath(f, src); near = os.path.join(root, os.path.dirname(rel))
    raw = open(f, "rb").read().decode(); nl = "\r\n" if "\r\n" in raw else "\n"; t = raw.replace("\r\n", "\n")
    a = model(t, near); P = pairs(a)
    assert all("world" in p for p in P), P
    ex = sorted({x for p in P for x in p if x != "world"})
    if rel.replace("\\", "/").startswith("dg5f/"): ex = sorted(set(ex) | {"link_2_2", "link_3_2", "link_4_2"})  # same list on both hands; these touch the hull soon after the zero pose
    M, com, I, kids, parts = palm_inertia(os.path.join(root, rel[:-4] + ".urdf"))
    off = max(abs(kids[a.body(i).name] - a.body_pos[i]).max() for i in range(1, a.nbody) if a.body_parentid[i] == 0)
    assert off < 1e-5, (rel, off)  # the URDF root frame is the MJCF world frame
    F = lambda v: " ".join("%.6g" % (0 if abs(x) < 1e-12 else x) for x in v)
    inert = f'      <inertial pos="{F(com)}" mass="{M:.6g}" fullinertia="{F([I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]])}"/>\n'
    n = re.sub(r"(<worldbody>\n)((?:    <geom [^\n]*/>\n)+)", lambda k: k[1] + '    <body name="palm">\n' + inert + re.sub("(?m)^(?=.)", "  ", k[2]) + "    </body>\n", t, count=1)
    assert n != t
    n = n.replace("  </worldbody>\n", "  </worldbody>\n\n  <!-- The convex hull of the palm covers the finger bases -->\n  <contact>\n" + "".join(f'    <exclude body1="palm" body2="{x}"/>\n' for x in ex) + "  </contact>\n", 1).replace("joing_", "joint_")
    b = model(n, near)
    da, db = mujoco.MjData(a), mujoco.MjData(b)
    err = 0
    for _ in range(50):  # same kinematics at random poses
        q = np.random.uniform(a.jnt_range[:, 0], a.jnt_range[:, 1]); da.qpos[:] = db.qpos[:] = q
        mujoco.mj_kinematics(a, da); mujoco.mj_kinematics(b, db); err = max(err, abs(da.geom_xpos - db.geom_xpos).max())
    same = np.array_equal(a.body_mass[1:], b.body_mass[2:]) and np.array_equal(a.jnt_range, b.jnt_range)
    print(f"{mujoco.__version__} {rel}: contacts {len(P)} -> {len(pairs(b))}, motion {drift(a):.2f} -> {drift(b):.4f} rad, pose diff {err:.1e} m, moving links same {same}, palm {b.body("palm").mass[0]:.4f} kg = {"+".join(parts)}, excludes {len(ex)}", flush=True)
    o = os.path.join(out, rel); os.makedirs(os.path.dirname(o), exist_ok=True); open(o, "wb").write(n.replace("\n", nl).encode())
