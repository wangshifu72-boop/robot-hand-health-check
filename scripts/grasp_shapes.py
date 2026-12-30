"""Paired grasps of a cylinder, ball and box: model as shipped against patched. Same object, offset, targets and pull for both.
usage: grasp_shapes.py <shipped menagerie> <patched menagerie> <out.csv> <n> [seed0]"""
import csv, sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from grasp import trial
if __name__ == "__main__":
    a, b, out, n = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]); s0 = int(sys.argv[5]) if len(sys.argv) > 5 else 1000
    # last field True: the left hand gets the right hand's thumb command, also on the shipped model, where th_axl turns the other way
    C = [(h, v, o, same) for h, v, same in (("shadow", "wrist shipped", False), ("leap", "right shipped", False), ("leap", "left shipped", False), ("leap", "left shipped", True)) for o in ("cylinder", "sphere", "box")]
    jobs = [(r, h, v, s, o, same) for h, v, o, same in C for r in (a, b) for s in range(s0, s0 + n)]
    with ProcessPoolExecutor(14) as ex: R = list(ex.map(trial, jobs, chunksize=4))
    w = csv.writer(open(out, "w", newline="", encoding="utf-8")); w.writerow("model object same_command hand variant seed radius direction n_links thumb_touch hold_N mujoco".split())
    w.writerows([["shipped" if j[0] == a else "patched", j[4], int(j[5])] + r for j, r in zip(jobs, R)])
    g = np.random.default_rng(0)
    for i, (h, v, o, same) in enumerate(C):
        x, y = (np.array([[r[7], r[6]] for r in R[(2 * i + k) * n:(2 * i + k + 1) * n]], float) for k in (0, 1)); d = y[:, 0] - x[:, 0]; bs = g.choice(d, (4000, n)).mean(1)
        print(f"{h} {v.split()[0]:5} {o:8} {"same command" if same else "":12} hold {x[:,0].mean():5.1f} -> {y[:,0].mean():5.1f} N, diff {d.mean():+.2f} [{np.quantile(bs,.025):+.2f}, {np.quantile(bs,.975):+.2f}]; no grasp {np.mean(x[:,0]==0):.0%} -> {np.mean(y[:,0]==0):.0%}; thumb touches {x[:,1].mean():.0%} -> {y[:,1].mean():.0%}; |diff|>20%: {np.mean(abs(d)>.2*np.maximum(x[:,0],1)):.0%}", flush=True)
