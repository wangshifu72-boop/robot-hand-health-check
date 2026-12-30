"""LEAP: can the thumb oppose the fingers inside the declared joint ranges? usage: leap_opposition.py <menagerie> [n]
Random in-range poses of the thumb and one finger at a time, no self-collision deeper than 1 mm. Fingertip = centre of the tip geom."""
import sys, os; sys.path.insert(0, os.path.dirname(__file__))
import mujoco, numpy as np
from concurrent.futures import ProcessPoolExecutor
from grasp import spec
root = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 30000
def run(a):
    var, f = a
    m = spec(root, "leap", var).compile(); d = mujoco.MjData(m); rng = np.random.default_rng(0)
    J = [m.joint(x) for x in ("th_cmc", "th_axl", "th_mcp", "th_ipl", f + "_mcp", f + "_rot", f + "_pip", f + "_dip")]
    U = rng.random((n, 8)); lo = np.array([j.range[0] for j in J]); hi = np.array([j.range[1] for j in J]); adr = [j.qposadr[0] for j in J]
    tip = lambda b: max(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(b).id and m.geom_contype[g])
    a, b = tip("th_ds"), tip(f + "_ds"); D = np.zeros(n); ok = np.zeros(n, bool)
    for i in range(n):
        d.qpos[:] = 0; d.qpos[adr] = lo + U[i] * (hi - lo); mujoco.mj_fwdPosition(m, d)
        D[i] = 1000 * np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]); ok[i] = all(c.dist > -0.001 for c in d.contact)
    return var, f, 100 * np.mean(ok & (D < 50)), D[ok].min(), 100 * ok.mean()
if __name__ == "__main__":
    J = [(v, f) for v in ("right shipped", "right ranges", "left shipped", "left ranges") for f in ("if", "mf", "rf")]
    with ProcessPoolExecutor(12) as ex:
        for v, f, p, mn, k in ex.map(run, J): print(f"{v:14s} thumb-{f}: poses with tips within 50 mm {p:.2f}%   closest {mn:.0f} mm   collision-free {k:.0f}%")
