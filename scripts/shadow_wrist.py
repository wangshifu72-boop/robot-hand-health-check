"""Shadow Hand: what changes when the two wrist joints are removed (hand fixed to the world)?

usage: python shadow_wrist.py <menagerie dir> [right|left ...]
Prints contacts at the zero pose and how far each finger-base joint moves under a pure torque.
"""
import sys
import mujoco
import numpy as np

root = sys.argv[1]
sides = sys.argv[2:] or ["right", "left"]
N = mujoco.mjtObj


def build(side, wrist, exclude=False):
    p = side[0] + "h_"
    s = mujoco.MjSpec.from_file(f"{root}/shadow_hand/{side}_hand.xml")
    if not wrist:
        for j in ("WRJ1", "WRJ2"):
            s.delete(s.actuator(p + "A_" + j))
            s.delete(s.joint(p + j))
    if exclude:
        for b in ("ffknuckle", "mfknuckle", "rfknuckle", "lfmetacarpal"):
            s.add_exclude(bodyname1=p + "palm", bodyname2=p + b)
    return s.compile()


def name(m, t, i):
    return mujoco.mj_id2name(m, t, i)


def contacts(m):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    out = {}
    for c in d.contact:
        k = tuple(name(m, N.mjOBJ_BODY, m.geom_bodyid[g]) for g in c.geom)
        n, dist = out.get(k, (0, 9))
        out[k] = (n + 1, min(dist, c.dist))
    return out


def push(m, jnt, tau, T=1.0):
    """Joint travel after T seconds of constant torque, gravity off, actuators off."""
    m.opt.gravity[:] = 0
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ACTUATION
    d = mujoco.MjData(m)
    j = m.joint(jnt)
    d.qfrc_applied[j.dofadr[0]] = tau
    while d.time < T:
        mujoco.mj_step(m, d)
    return float(d.qpos[j.qposadr[0]])


print("mujoco", mujoco.__version__)
for side in sides:
    p = side[0] + "h_"
    for label, kw in (("as shipped", dict(wrist=True)), ("wrist removed", dict(wrist=False)),
                      ("wrist removed + 4 excludes", dict(wrist=False, exclude=True))):
        m = build(side, **kw)
        c = contacts(m)
        print(f"\n[{side}] {label}: ncon={sum(n for n, _ in c.values())}")
        for (a, b), (n, dist) in c.items():
            print(f"   {a} - {b}: {n} contacts, deepest {1000 * dist:.2f} mm")
        for j in ("FFJ4", "MFJ4", "RFJ4", "LFJ4", "LFJ5", "THJ5", "THJ4", "FFJ3"):
            r = m.joint(p + j).range
            row = [push(m, p + j, t) for t in (-1, 1, -6, 6)]
            print(f"   {j} range [{r[0]:+.3f} {r[1]:+.3f}]  -1/+1 N.m: {row[0]:+.4f} {row[1]:+.4f}   -6/+6 N.m: {row[2]:+.4f} {row[3]:+.4f}")
