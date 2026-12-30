"""Fused body inertias of every URDF listed on stdin, as this MuJoCo version imports it. usage: fuse_dump.py out.json < list"""
import sys, json, re, xml.etree.ElementTree as ET, mujoco
sys.stdin.reconfigure(encoding="utf-8"); out={}
for f in sys.stdin.read().split("\n"):
    f=f.strip()
    if not f: continue
    try:
        r=ET.fromstring(re.sub(r"<\?xml.*?\?>","",open(f,encoding="utf-8",errors="replace").read()))
        if r.tag!="robot": continue
        for e in list(r):
            if e.tag not in ("link","joint"): r.remove(e)
        for l in r.findall("link"):
            for k in ("visual","collision"):
                for e in l.findall(k): l.remove(e)
        b=ET.SubElement(r,"mujoco"); ET.SubElement(b,"compiler",dict(fusestatic="true",balanceinertia="true",boundmass="1e-9",boundinertia="1e-15",discardvisual="true"))
        m=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding="unicode"))
        out[f]={m.body(k).name:[float(m.body_mass[k]),m.body_ipos[k].tolist(),m.body_iquat[k].tolist(),m.body_inertia[k].tolist()] for k in range(1,m.nbody)}
    except Exception as e: out[f]=str(e)[:100]
json.dump(out,open(sys.argv[1],"w",encoding="utf-8"))
print(mujoco.__version__,len(out),"urdf,",sum(isinstance(v,str) for v in out.values()),"failed")
