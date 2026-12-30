"""Find published MJCF files whose merged inertias match MuJoCo 3.3.3-3.10 URDF import and not the URDF itself.
usage: fuse_scan.py good.json bad1.json [bad2.json ...] < list of xml files"""
import sys, json, re, xml.etree.ElementTree as ET, numpy as np
sys.stdin.reconfigure(encoding="utf-8"); sys.stdout.reconfigure(encoding="utf-8")
D=[json.load(open(f,encoding="utf-8")) for f in sys.argv[1:]]
def rot(q):
    w,x,y,z=np.array(q)/np.linalg.norm(q); return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def T(q,I): R=rot(q); return R@np.diag(I)@R.T
def err(p,u): 
    J=p[2]; K=T(u[2],u[3]); return np.linalg.norm(p[1]-np.array(u[1]))*1e3, np.abs(J-K).max()/max(np.abs(J).max(),1e-15)*100
fl=lambda s:np.array([float(x) for x in s.split()])
for x in sys.stdin.read().split("\n"):
    x=x.strip()
    if not x: continue
    try: r=ET.fromstring(re.sub(r"<\?xml.*?\?>","",open(x,encoding="utf-8",errors="replace").read()))
    except Exception: continue
    pub={}
    for e in r.iter("body"):
        i=e.find("inertial")
        if i is None or not i.get("mass") or not e.get("name"): continue
        if i.get("fullinertia"): a=fl(i.get("fullinertia")); J=np.array([[a[0],a[3],a[4]],[a[3],a[1],a[5]],[a[4],a[5],a[2]]])
        elif i.get("diaginertia"): J=T(fl(i.get("quat") or "1 0 0 0"),fl(i.get("diaginertia")))
        else: continue
        pub[e.get("name")]=(float(i.get("mass")),fl(i.get("pos") or "0 0 0"),J)
    if len(pub)<3: continue
    best=None
    for u,g in D[0].items():
        if isinstance(g,str): continue
        rows=[]; ok=same=0
        for n,p in pub.items():
            if n not in g or abs(g[n][0]-p[0])>.003*max(p[0],1e-6): continue
            same+=1; e0=err(p,g[n])
            if e0[0]<.1 and e0[1]<3: ok+=1; continue
            for d,nm in zip(D[1:],sys.argv[2:]):
                b=d.get(u)
                if isinstance(b,dict) and n in b:
                    e1=err(p,b[n])
                    if e1[0]<.1 and e1[1]<3: rows.append((n,p[0],*e0,nm.split("/")[-1][:-5])); break
        if same>=.5*len(pub) and (best is None or (same,ok,len(rows))>best[0]): best=((same,ok,len(rows)),u,rows)
    if best: print(f"{'BAD ' if best[2] else 'ok  '} {x} | {best[1].split('/')[-1].split('~')[-1]} | mass-matched {best[0][0]}/{len(pub)}, correct {best[0][1]}, bug fingerprint {best[0][2]}"+"".join(f"\n        {n}: {m:.3f} kg, centre of mass off {a:.1f} mm, inertia off {b:.0f}% [{v}]" for n,m,a,b,v in best[2]))
