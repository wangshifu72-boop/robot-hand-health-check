"""Links whose mass and inertia do not fit together, read from URDF and MJCF text. usage: gyration.py file_or_folder [...]
Radius of gyration k = sqrt(trace(I) / 2m). A solid sphere of density rho has k = 0.775 R, so k also gives a density if the link were compact."""
import glob, os, sys, xml.etree.ElementTree as ET
import numpy as np
sys.stdout.reconfigure(encoding="utf-8")
F = [f for a in sys.argv[1:] for f in ([a] if os.path.isfile(a) else glob.glob(a + "/**/*.urdf", recursive=True) + glob.glob(a + "/**/*.xml", recursive=True))]
seen = {}; n = links = 0
for f in F:
    try: r = ET.parse(f).getroot()
    except Exception: continue
    L = []
    if r.tag == "robot":
        for l in r.findall("link"):
            i = l.find("inertial")
            if i is None or i.find("mass") is None or i.find("inertia") is None: continue
            g = lambda k: float(i.find("inertia").get(k) or 0)
            try: L.append((l.get("name"), float(i.find("mass").get("value")), np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])))
            except ValueError: pass
    elif r.tag in ("mujoco", "mujocoinclude"):
        for b in r.iter("body"):
            i = b.find("inertial")
            if i is None or not i.get("mass"): continue
            v = [float(x) for x in (i.get("diaginertia") or i.get("fullinertia") or "").split()]
            if len(v) == 3: I = np.diag(v)
            elif len(v) == 6: I = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
            else: continue
            L.append((b.get("name"), float(i.get("mass")), I))
    else: continue
    n += 1; links += len(L)
    for name, m, I in L:
        if m < 1e-3: continue
        t = np.trace(I)
        if t <= 0: w = "inertia zero or negative"; k = 0
        else:
            k = (t / 2 / m) ** .5; rho = m / (4 / 3 * np.pi * (k / .775) ** 3); w = ""
            if rho > 20000: w = f"too small: as dense as {rho:.0f} kg/m3"
            elif k > .6 or rho < 1: w = "too large"
        if w: seen.setdefault((name, round(m, 4), round(k * 1e3, 1), w), []).append(f)
print(n, "files", links, "links")
for (name, m, k, w), fs in sorted(seen.items(), key=lambda x: -x[0][1]): print(f"{name}  {m} kg  k {k} mm  {w}  | {len(fs)}x {os.path.relpath(fs[0])}")
