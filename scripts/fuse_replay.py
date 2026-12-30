"""Import a URDF with this MuJoCo version (meshes removed) and compare every fused body with a published MJCF.
usage: fuse_replay.py model.xml model.urdf"""
import sys, re, xml.etree.ElementTree as ET, numpy as np, mujoco
r=ET.parse(sys.argv[2]).getroot()
for e in list(r.findall("mujoco")): r.remove(e)
for l in r.findall("link"):
    for k in ("visual","collision"):
        for e in l.findall(k): l.remove(e)
b=ET.SubElement(r,"mujoco"); ET.SubElement(b,"compiler",{"fusestatic":"true","balanceinertia":"true","boundmass":"1e-9","boundinertia":"1e-15","discardvisual":"true"})
m=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding="unicode"))
pub={}
for e in ET.parse(sys.argv[1]).getroot().iter("body"):
    i=e.find("inertial")
    if i is not None and i.get("diaginertia"): pub[e.get("name")]=[np.array([float(x) for x in (i.get(k) or d).split()]) for k,d in (("pos","0 0 0"),("quat","1 0 0 0"),("diaginertia",""))]
def T(q,I):
    R=np.zeros(9); mujoco.mju_quat2Mat(R,q/np.linalg.norm(q)); R=R.reshape(3,3); return R@np.diag(I)@R.T
n=0; bad=[]
for k in range(1,m.nbody):
    a=m.body(k).name
    if a not in pub: continue
    p,q,I=pub[a]; n+=1; dc=np.linalg.norm(p-m.body_ipos[k])*1e3; J=T(q,I); K=T(m.body_iquat[k],m.body_inertia[k]); di=np.abs(J-K).max()/np.abs(J).max()*100
    if dc>.05 or di>1: bad.append(f"{a} {dc:.1f}mm {di:.0f}%")
print(f"{mujoco.__version__}: {n} bodies compared, {len(bad)} differ: {'; '.join(bad[:6])}")
