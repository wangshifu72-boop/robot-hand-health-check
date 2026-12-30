"""LEAP: match every Menagerie joint to its source-URDF joint by moving it, then compare ranges.
usage: leap_vs_urdf.py menagerie.xml source.urdf"""
import sys, xml.etree.ElementTree as E
import mujoco, numpy as np
mj, urdf = sys.argv[1:3]
r = E.parse(urdf).getroot()
for l in r.findall("link"):
    for t in ("visual", "collision"):
        for x in l.findall(t): l.remove(x)
    if l.find("inertial") is None:
        l.append(E.fromstring('<inertial><mass value="1e-6"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial>'))
M = E.SubElement(r, "mujoco"); E.SubElement(M, "compiler", dict(fusestatic="false", balanceinertia="true", discardvisual="false"))
U = mujoco.MjModel.from_xml_string(E.tostring(r, encoding="unicode")); H = mujoco.MjModel.from_xml_path(mj)
O = mujoco.mjtObj
def chain(m):  # joints ordered finger by finger
    return [(mujoco.mj_id2name(m, O.mjOBJ_JOINT, j), mujoco.mj_id2name(m, O.mjOBJ_BODY, m.jnt_bodyid[j]), float(m.body_mass[m.jnt_bodyid[j]])) for j in range(m.njnt)]
cu, ch = chain(U), chain(H)
def axis_pose(m, q):
    d = mujoco.MjData(m); d.qpos[:] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); return d.xanchor.copy(), d.xaxis.copy()
def rel(m, js, q):  # frame-free: mutual distance and angle between successive joint axes of one finger
    p, a = axis_pose(m, q); out = []
    for i, j in ((js[x], js[y]) for x in range(len(js)) for y in range(x + 1, len(js))):
        n = np.cross(a[i], a[j]); w = p[j] - p[i]
        dist = np.linalg.norm(np.cross(w, a[i])) if np.linalg.norm(n) < 1e-6 else abs(w @ n) / np.linalg.norm(n)
        out += [1000 * dist, np.degrees(np.arccos(np.clip(a[i] @ a[j], -1, 1)))]
    return np.array(out)
fing = [list(range(k, k + 4)) for k in range(0, 16, 4)]
rng = np.random.default_rng(1)
for f in fing:
    qs = [np.zeros(16)] + [np.zeros(16) for _ in range(5)]
    for q in qs[1:]: q[f] = rng.uniform(-.3, 1.0, 4)
    err = max(abs(rel(H, f, q) - rel(U, f, q)).max() for q in qs)
    print("finger", [ch[i][0] for i in f], "<->", [cu[i][0] for i in f], f"axis geometry mismatch over 6 poses: {err:.3f} (mm/deg)")
    for i in f:
        a, b = H.jnt_range[i], U.jnt_range[i]
        print(f"   {ch[i][0]:8s} mass {ch[i][2]:.3f} range {np.round(a,3)}   URDF joint {cu[i][0]:3s} -> {cu[i][1]:16s} mass {cu[i][2]:.3f} range {np.round(b,3)}   {'' if np.allclose(a,b,atol=2e-3) else '<<< DIFFERENT'}")
