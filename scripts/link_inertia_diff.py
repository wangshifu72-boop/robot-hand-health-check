"""Compare each body's inertia in an MJCF with the URDF, in the link frame, after merging fixed links. usage: link_inertia_diff.py model.xml model.urdf"""
import sys, re, xml.etree.ElementTree as ET, numpy as np, mujoco, importlib.util, pathlib, contextlib, io
sys.stdout.reconfigure(encoding="utf-8")
sp=importlib.util.spec_from_file_location("mu",pathlib.Path(__file__).with_name("mjcf_vs_urdf.py")); mu=importlib.util.module_from_spec(sp); sp.loader.exec_module(mu)
with contextlib.redirect_stdout(io.StringIO()): m=mu.load(sys.argv[1])
U=mu.Urdf(sys.argv[2])
def parts(l,R,p):
    i=U.L[l].find("inertial"); out=[]
    if i is not None:
        t,Q=mu.org(i); a=i.find("inertia"); g=lambda k:float(a.get(k,0)); I=np.array([[g("ixx"),g("ixy"),g("ixz")],[g("ixy"),g("iyy"),g("iyz")],[g("ixz"),g("iyz"),g("izz")]])
        out.append((l,float(i.find("mass").get("value")),p+R@t,R@Q@I@Q.T@R.T))
    for j in U.kids.get(l,[]):
        if j.get("type")=="fixed": t,Q=mu.org(j); out+=parts(j.find("child").get("link"),R@Q,p+R@t)
    return out
def comb(ps):
    M=sum(x[1] for x in ps); c=sum(x[1]*x[2] for x in ps)/M; I=sum(x[3]+x[1]*((x[2]-c)@(x[2]-c)*np.eye(3)-np.outer(x[2]-c,x[2]-c)) for x in ps); return M,c,I
np.set_printoptions(precision=3,suppress=False,linewidth=170)
for b in range(1,m.nbody):
    n=m.body(b).name
    if n not in U.L: print("not in urdf:",n); continue
    ps=parts(n,np.eye(3),np.zeros(3))
    if not ps: continue
    M,c,I=comb(ps); R=np.zeros(9); mujoco.mju_quat2Mat(R,m.body_iquat[b]); R=R.reshape(3,3); J=R@np.diag(m.body_inertia[b])@R.T
    if abs(M-m.body_mass[b])>.002*M or np.abs(c-m.body_ipos[b]).max()>2e-4 or np.abs(I-J).max()>.03*np.abs(I).max():
        print(f"{n}: mass {m.body_mass[b]:.4f}/{M:.4f} com mm {m.body_ipos[b]*1e3} / {c*1e3}\n   mjcf I {J[np.triu_indices(3)]}\n   urdf I {I[np.triu_indices(3)]}   merged {[x[0] for x in ps]}")
