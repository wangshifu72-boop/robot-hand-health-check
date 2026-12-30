"""Shadow Hand: does lowering the tops of the palm / metacarpal collision boxes fix both problems?
usage: python shadow_geomfix.py <menagerie dir>
For each cut (mm): contacts with the wrist fixed, reach of J3 as shipped, reach of J4 / LFJ5 with the wrist fixed."""
import sys
import mujoco
import numpy as np

root = sys.argv[1]
B = mujoco.mjtGeom.mjGEOM_BOX


def cut_top(g, dz):
    """Lower the +z face of an axis-aligned box by dz, bottom face stays."""
    g.size = [g.size[0], g.size[1], g.size[2] - dz / 2]
    g.pos = [g.pos[0], g.pos[1], g.pos[2] - dz / 2]


def build(side, palm_mm, meta_mm, gap_mm, wrist):
    p = side[0] + "h_"
    s = mujoco.MjSpec.from_file(f"{root}/shadow_hand/{side}_hand.xml")
    for g in s.body(p + "palm").geoms:
        if g.type == B and g.pos[2] + g.size[2] > 0.0865 and abs(g.quat[0]) > 0.9999:
            cut_top(g, palm_mm / 1000)
    for g in s.body(p + "lfmetacarpal").geoms:
        if g.type == B:
            cut_top(g, meta_mm / 1000)
            sx = 1 if side == "right" else -1  # palm lies on the index side
            g.size = [g.size[0] - gap_mm / 2000, g.size[1], g.size[2]]
            g.pos = [g.pos[0] - sx * gap_mm / 2000, g.pos[1], g.pos[2]]
    if not wrist:
        for j in ("WRJ1", "WRJ2"):
            s.delete(s.actuator(p + "A_" + j)); s.delete(s.joint(p + j))
    m = s.compile()
    m.opt.gravity[:] = 0
    return m, p


def reach(m, act, target, T=1.5):
    d = mujoco.MjData(m)
    d.ctrl[m.actuator(act).id] = target
    while d.time < T:
        mujoco.mj_step(m, d)
    return d.qpos[m.jnt_qposadr[m.actuator(act).trnid[0]]]


if __name__ == "__main__":
    print("mujoco", mujoco.__version__)
    for side in ("right", "left"):
        for palm, meta, gap in ((0, 0, 0), (1, 1.2, .3), (1.1, 1.3, .5), (1.5, 1.5, .5), (1.5, 1.5, 1), (2, 2, 1)):
            m, p = build(side, palm, meta, gap, True)
            j3 = [reach(m, f"{p}A_{f}J3", 1.5708) for f in ("FF", "MF", "RF", "LF")]
            n, p = build(side, palm, meta, gap, False)
            d = mujoco.MjData(n); mujoco.mj_forward(n, d)
            j4 = [reach(n, f"{p}A_{f}J4", -0.349) for f in ("FF", "MF", "RF", "LF")]
            j5 = reach(n, p + "A_LFJ5", 0.7854)
            print(f"{side} palm -{palm} meta -{meta} gap {gap} mm | J3 {np.round(j3, 3)} | wrist fixed: ncon {d.ncon} J4 {np.round(j4, 3)} LFJ5 {j5:.3f}")
