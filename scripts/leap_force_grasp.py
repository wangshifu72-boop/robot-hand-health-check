"""Paired cylinder grasps, LEAP right hand, without and with forcerange +-0.95. usage: leap_force_grasp.py <root> <n>"""
import sys; sys.path.insert(0,"scripts")
import numpy as np, mujoco, csv, grasp
from concurrent.futures import ProcessPoolExecutor
_spec=grasp.spec
def capped(root,hand,var):
    s=_spec(root,hand,var.replace(" cap",""))
    if var.endswith(" cap"):
        for a in s.actuators: a.forcelimited=1; a.forcerange=[-.95,.95]
    return s
def job(a): grasp.spec=lambda r,h,v: capped(r,h,a[4]); return grasp.trial(a[:4])
if __name__=="__main__":
    root,n=sys.argv[1],int(sys.argv[2]); T=[(root,"leap","right shipped",s,v) for v in ("right shipped","right shipped cap") for s in range(n)]
    with ProcessPoolExecutor(10) as ex: R=list(ex.map(job,T,chunksize=4))
    csv.writer(open("results/leap_force_grasp.csv","w",newline="")).writerows([[t[4]]+list(r) for t,r in zip(T,R)])
    x,y=(np.array([r[7] for r in q],float) for q in (R[:n],R[n:])); dd=y-x; bs=np.random.default_rng(0).choice(dd,(4000,n)).mean(1)
    print(f"pull-out force: no limit {x.mean():.1f} N (median {np.median(x):.1f}), 0.95 N.m limit {y.mean():.1f} N (median {np.median(y):.1f}), diff {dd.mean():+.1f} [{np.quantile(bs,.025):+.1f},{np.quantile(bs,.975):+.1f}], no grasp {np.mean(x==0):.0%}/{np.mean(y==0):.0%}, at scale cap {np.mean(x>=x.max()-.01):.0%}")
