"""LEAP left thumb: which sign of each joint reproduces the source URDF, and which way does each joint move the tip?
usage: leap_left_sign.py <menagerie/leap_hand dir> <dex-urdf leap_hand dir>"""
import sys, itertools, xml.etree.ElementTree as E
import mujoco, numpy as np
hd, ud = sys.argv[1:3]
def urdf(path):
    r = E.parse(path).getroot()
    for l in r.findall("link"):
        for t in ("visual", "collision"):
            for x in l.findall(t): l.remove(x)
        if l.find("inertial") is None:
            l.append(E.fromstring('<inertial><mass value="1e-6"/><inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/></inertial>'))
    M = E.SubElement(r, "mujoco"); E.SubElement(M, "compiler", dict(fusestatic="false", balanceinertia="true"))
    return mujoco.MjModel.from_xml_string(E.tostring(r, encoding="unicode"))
def cloud(m, q, names, com):
    """Mutual distances of points fixed in the links (invariant to mirroring): joint anchors, or link centres of mass."""
    d = mujoco.MjData(m)
    for k, v in q.items(): d.qpos[m.jnt_qposadr[m.joint(k).id]] = v
    mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
    j = [m.joint(n).id for n in names]
    x = d.xipos[m.jnt_bodyid[j]] if com else np.vstack([d.xanchor[j], d.xanchor[j] + 0.05 * d.xaxis[j]])
    return np.linalg.norm(x[:, None] - x[None], axis=-1)
T = ["th_cmc", "th_axl", "th_mcp", "th_ipl"]; F = ["if_mcp", "if_rot", "if_pip", "if_dip", "rf_mcp", "rf_dip"]; UF = ["1", "0", "2", "3", "9", "11"]
rng = np.random.default_rng(0)
Q = rng.uniform(-.3, 1.0, (8, 4))
L, R = (mujoco.MjModel.from_xml_path(f"{hd}/{s}_hand.xml") for s in ("left", "right"))
UL, UR = (urdf(f"{ud}/leap_hand_{s}.urdf") for s in ("left", "right"))
def best(A, na, B, nb, extra_a, extra_b, label, com=False):
    res = []
    for s in itertools.product((1, -1), repeat=4):
        e = max(1000 * abs(cloud(A, dict(zip(na, q)), extra_a + na, com) - cloud(B, dict(zip(nb, q * s)), extra_b + nb, com)).max() for q in Q)
        res.append((round(e, 2), s))
    print(label, [(float(e), s) for e, s in sorted(res)[:3]])
UT = ["12", "13", "14", "15"]
best(R, T, UR, UT, F, UF, "right MJCF vs right URDF:")
best(L, T, UL, UT, F, UF, "left  MJCF vs left  URDF:")
best(R, T, L, T, F, F, "right MJCF vs left MJCF (mirror, com):", True)
best(UR, UT, UL, UT, UF, UF, "right URDF vs left URDF (mirror, com):", True)
for m, n, t in ((R, T, "right MJCF"), (UR, UT, "right URDF"), (L, T, "left MJCF"), (UL, UT, "left URDF")):
    print(t, {k: (np.round(m.joint(k).range, 3).tolist(), np.round(m.jnt_axis[m.joint(k).id], 2).tolist()) for k in n})
