"""Does an MJCF carry the wrong inertias that MuJoCo 3.3.3-3.10.0 produced when importing a URDF with fixed joints?

usage: python urdf_merge_check.py model.xml model.urdf      (numpy only; meshes are not needed)

Merges each link with the links fixed to it, using the parallel axis theorem, and compares mass, centre of mass and
inertia with the <inertial> of the body of the same name. Bodies whose mass differs were changed for another reason
and are listed separately.
"""
import sys
import xml.etree.ElementTree as ET

import numpy as np


def rpy(r, p, y):
    (cr, cp, cy), (sr, sp, sy) = np.cos([r, p, y]), np.sin([r, p, y])
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def quat(q):
    w, x, y, z = np.array(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def floats(s):
    return np.array([float(v) for v in s.split()])


def frame(e):
    o = e.find("origin")
    get = lambda k: floats((o.get(k) if o is not None else None) or "0 0 0")
    return get("xyz"), rpy(*get("rpy"))


urdf = ET.parse(sys.argv[2]).getroot()
links = {l.get("name"): l for l in urdf.findall("link")}
fixed = {}
for j in urdf.findall("joint"):
    if j.get("type") == "fixed":
        fixed.setdefault(j.find("parent").get("link"), []).append(j)


def parts(name, R, p):
    i = links[name].find("inertial")
    if i is not None:
        c, Q = frame(i)
        a = {k: float(v) for k, v in i.find("inertia").attrib.items()}
        g = lambda k: a.get(k, 0.0)
        I = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])
        yield float(i.find("mass").get("value")), p + R @ c, R @ Q @ I @ Q.T @ R.T
    for j in fixed.get(name, []):
        c, Q = frame(j)
        yield from parts(j.find("child").get("link"), R @ Q, p + R @ c)


wrong = other = same = 0
for b in ET.parse(sys.argv[1]).getroot().iter("body"):
    n, i = b.get("name"), b.find("inertial")
    if n not in links or i is None:
        continue
    P = [x for x in parts(n, np.eye(3), np.zeros(3)) if x[0] > 0]
    if not P:
        continue
    M = sum(x[0] for x in P)
    c = sum(x[0] * x[1] for x in P) / M
    I = sum(x[2] + x[0] * ((x[1] - c) @ (x[1] - c) * np.eye(3) - np.outer(x[1] - c, x[1] - c)) for x in P)
    if i.get("fullinertia"):
        a = floats(i.get("fullinertia"))
        J = np.array([[a[0], a[3], a[4]], [a[3], a[1], a[5]], [a[4], a[5], a[2]]])
    else:
        Q = quat(floats(i.get("quat") or "1 0 0 0"))
        J = Q @ np.diag(floats(i.get("diaginertia"))) @ Q.T
    m, dc = float(i.get("mass")), np.linalg.norm(floats(i.get("pos")) - c) * 1000
    di = abs(I - J).max() / abs(I).max() * 100
    if abs(m - M) > 0.003 * M:
        other += 1
        print(f"  mass differs  {n}: {m:.4f} kg, URDF {M:.4f} kg")
    elif (dc > 0.1 or di > 3) and len(P) > 1:
        wrong += 1
        print(f"  WRONG MERGE?  {n}: {M:.4f} kg from {len(P)} links, centre of mass off by {dc:.1f} mm, inertia by {di:.0f} %")
    elif dc > 0.1 or di > 3:
        other += 1
        print(f"  differs, but nothing was merged here  {n}: centre of mass {dc:.1f} mm, inertia {di:.0f} %")
    else:
        same += 1
print(f"{same} bodies agree, {wrong} look wrongly merged, {other} differ for another reason")
