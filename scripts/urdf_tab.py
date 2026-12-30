"""Print joint limits/effort and link masses of a URDF. usage: python -I urdf_tab.py file.urdf"""
import sys, xml.etree.ElementTree as E
r = E.parse(sys.argv[1]).getroot(); print("##", sys.argv[1])
for j in r.findall("joint"):
    if j.get("type") in ("revolute", "prismatic", "continuous"):
        l = j.find("limit"); dy = j.find("dynamics"); print("  J", j.get("name"), j.get("type"), dict(l.attrib) if l is not None else None, dict(dy.attrib) if dy is not None else "", "mimic" if j.find("mimic") is not None else "")
tot = 0
for k in r.findall("link"):
    i = k.find("inertial")
    if i is not None: x = float(i.find("mass").get("value")); tot += x; print("  L", k.get("name"), round(x, 5), end=";")
print("\n  total", round(tot, 4))
