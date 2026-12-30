"""Read-only URDF check: invalid inertias, geometry links without inertia, zero effort, and left/right differences."""
import sys,glob,os,re,xml.etree.ElementTree as ET,numpy as np
def load(p):
    r=ET.parse(p).getroot(); L={};J={}
    for l in r.iterfind("link"):
        i=l.find("inertial"); g=len(l.findall("collision"))+len(l.findall("visual"))
        if i is None: L[l.get("name")]=(None,None,g); continue
        me=i.find("mass"); m=float(me.get("value")) if me is not None else 0.; t=i.find("inertia")
        f=lambda k: float(t.get(k,0)) if t is not None else 0.
        L[l.get("name")]=(m,np.array([[f("ixx"),f("ixy"),f("ixz")],[f("ixy"),f("iyy"),f("iyz")],[f("ixz"),f("iyz"),f("izz")]]),g)
    for j in r.iterfind("joint"):
        if j.get("type") in("fixed","floating"): continue
        k=j.find("limit"); J[j.get("name")]=tuple(float(k.get(x,0)) if k is not None else 0. for x in("lower","upper","effort","velocity"))+(j.find("mimic") is not None,)
    return L,J
def one(p):
    L,J=load(p); out=["mass %.4f"%sum(v[0] or 0 for v in L.values()),"joints %d"%len(J)]
    for n,(m,I,g) in L.items():
        if m is None: continue
        w=np.linalg.eigvalsh(I)
        if m>0 and (w[0]<=0 or w[0]+w[1]<w[2]*(1-1e-6)): out.append("BADINERTIA %s m=%.4g eig=%s"%(n,m,np.array2string(w,precision=3)))
        if m>0 and w[2]>0 and w[2]/m>0.15**2: out.append("BIGINERTIA %s m=%.4g gyr=%.0fmm"%(n,m,1e3*np.sqrt(w[2]/m)))
    no=[n for n,v in L.items() if v[0] is None and v[2]]
    if no: out.append("NOINERTIAL-with-geom %d %s"%(len(no),no[:3]))
    z=[n for n,v in J.items() if v[2]==0]
    if z: out.append("ZEROEFFORT %d/%d %s"%(len(z),len(J),z[:3]))
    z=[n for n,v in J.items() if v[0]>=v[1]]
    if z: out.append("BADRANGE %s"%z[:4])
    return out
def key(n): return re.sub(r"(?i)(?<![a-z])(left|right|l|r|lh|rh)(?![a-z])","*",re.sub(r"(?i)left|right","*",n.replace("_"," "))).lower()
def pair(a,b):
    A,B=load(a),load(b); out=[]
    for k,(x,y) in {"mass":(A[0],B[0])}.items():
        x={key(n):v for n,v in x.items()}; y={key(n):v for n,v in y.items()}
        if set(x)!=set(y): out.append("link names differ %d"%len(set(x)^set(y)))
        for n in x:
            if n in y and x[n][0] is not None and y[n][0] is not None and abs(x[n][0]-y[n][0])>0.05*max(x[n][0],y[n][0],1e-3): out.append("MASS %s %.4g vs %.4g"%(n,x[n][0],y[n][0]))
            elif n in y and x[n][0] and y[n][0]:
                e,f=np.linalg.eigvalsh(x[n][1]),np.linalg.eigvalsh(y[n][1])
                if np.max(np.abs(e-f))>0.2*max(e.max(),f.max()): out.append("INERTIA %s %s vs %s"%(n,e,f))
    x={key(n):v for n,v in A[1].items()}; y={key(n):v for n,v in B[1].items()}
    for n in x:
        if n not in y: out.append("joint only one side "+n); continue
        p,q=x[n],y[n]
        same=abs(p[0]-q[0])+abs(p[1]-q[1])<.02; mir=abs(p[0]+q[1])+abs(p[1]+q[0])<.02
        if not(same or mir): out.append("RANGE %s [%.3f %.3f] vs [%.3f %.3f]"%(n,*p[:2],*q[:2]))
        if abs(p[2]-q[2])>1e-3*max(1,p[2]) : out.append("EFFORT %s %g vs %g"%(n,p[2],q[2]))
    return out
fs=sorted(f for d in sys.argv[1:] for f in glob.glob(d+"/**/*.urdf",recursive=True))
for f in fs:
    try: print(f,"|"," ; ".join(one(f)))
    except Exception as e: print(f,"ERR",repr(e)[:100])
print("---- pairs")
low={f.lower():f for f in fs}
for f in fs:
    for a,b in (("left","right"),("_l.","_r."),("-l","-r"),("_lh","_rh")):
        g=low.get(f.lower().replace(a,b))
        if g and g!=f and a in f.lower():
            try: o=pair(f,g); print(f,"<->",os.path.basename(g),"|"," ; ".join(o[:14]) or "same")
            except Exception as e: print(f,"ERR",repr(e)[:100])
            break
