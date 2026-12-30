"""Replace only the <inertial> lines that carry the wrong merge with values from the URDF (import with MuJoCo >= 3.14).
usage: fuse_fix.py model.xml model.urdf out.xml"""
import sys, re, json, subprocess, pathlib, os, tempfile, numpy as np, mujoco
assert tuple(int(x) for x in mujoco.__version__.split(".")[:2])>=(3,14)
x,u,o=sys.argv[1:]; H=pathlib.Path(__file__).parent; t=pathlib.Path(tempfile.mkdtemp())/"g.json"
subprocess.run([sys.executable,str(H/"fuse_dump.py"),str(t)],input=u.encode(),check=True,stdout=subprocess.DEVNULL); g=json.load(open(t))[u]
raw=open(x,"rb").read(); nl=b"\r\n" if b"\r\n" in raw else b"\n"; L=raw.decode("utf-8").split(nl.decode()); body=None; n=0
def T(q,I): R=np.zeros(9); mujoco.mju_quat2Mat(R,np.array(q)/np.linalg.norm(q)); R=R.reshape(3,3); return R@np.diag(I)@R.T
f=lambda s:[float(v) for v in s.split()]; F=lambda v:" ".join("%.6g"%(0 if abs(a)<1e-12 else a) for a in v)
for i,s in enumerate(L):
    m=re.search(r'<body [^>]*name="([^"]+)"',s)
    if m: body=m.group(1)
    if "<inertial" in s and body in g and "diaginertia" in s:
        a=dict(re.findall(r'(\w+)="([^"]*)"',s)); M,c,q,I=g[body]
        if abs(M-float(a["mass"]))>.003*M: continue
        J=T(f(a.get("quat","1 0 0 0")),f(a["diaginertia"])); K=T(q,I)
        if np.linalg.norm(np.array(f(a["pos"]))-c)<1e-4 and np.abs(J-K).max()<.03*np.abs(K).max(): continue
        L[i]=re.match(r"\s*",s).group(0)+f'<inertial pos="{F(c)}" quat="{F(q)}" mass="{a["mass"]}" diaginertia="{F(I)}" />'; n+=1
open(o,"wb").write(nl.decode().join(L).encode("utf-8")); print(pathlib.Path(o).name,n,"lines changed")
