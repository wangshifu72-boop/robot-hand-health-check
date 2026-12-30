"""Shipped vs patched Shadow Hand: J3 reach, and paired grasps on the right hand.
usage: shadow_final.py <shipped root> <patched root> [n grasps]"""
import sys, csv; sys.path.insert(0, "scripts")
import numpy as np, mujoco
from concurrent.futures import ProcessPoolExecutor
def reach(root, side):
    p = side[0] + "h_"; m = mujoco.MjModel.from_xml_path(f"{root}/shadow_hand/{side}_hand.xml"); m.opt.gravity[:] = 0; out = {}
    for f in ("FF", "MF", "RF", "LF"):
        d = mujoco.MjData(m); d.ctrl[m.actuator(f"{p}A_{f}J3").id] = 1.5708
        while d.time < 1.5: mujoco.mj_step(m, d)
        out[f + "J3"] = (round(float(d.joint(f"{p}{f}J3").qpos[0]), 3), d.ncon)
    return out
if __name__ == "__main__":
    a, b = sys.argv[1:3]; n = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    for r in (a, b):
        for s in ("right", "left"): print(r, s, reach(r, s), flush=True)
    if n:
        from grasp import trial
        with ProcessPoolExecutor(10) as ex: R = list(ex.map(trial, [(r, "shadow", "wrist shipped", s) for r in (a, b) for s in range(n)], chunksize=4))
        w = csv.writer(open("results/grasp_final_4.2.0.csv", "w", newline="", encoding="utf-8")); w.writerow("root hand variant seed radius direction n_links thumb_touch hold_N mujoco".split()); w.writerows([[("shipped", "patched")[i >= n]] + r for i, r in enumerate(R)])
        x, y = (np.array([r[7] for r in q], float) for q in (R[:n], R[n:])); dd = y - x; g = np.random.default_rng(0); bs = g.choice(dd, (4000, n)).mean(1)
        print(f"hold force shipped mean {x.mean():.2f} N, patched {y.mean():.2f} N, paired difference {dd.mean():+.2f} N, 95% CI [{np.quantile(bs,.025):+.2f}, {np.quantile(bs,.975):+.2f}]; no grasp {np.mean(x==0):.0%} / {np.mean(y==0):.0%}")
