"""python repro.py model.xml [...]   (MuJoCo 3.5 or newer)"""
import sys

import mujoco


def check(m, label):
    m.opt.gravity[:] = 0
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    pairs = {}
    for c in d.contact:
        k = tuple(m.body(m.geom_bodyid[g]).name for g in c.geom)
        pairs[k] = min(pairs.get(k, 0), c.dist)
    q0 = d.qpos.copy()
    while d.time < 2:
        mujoco.mj_step(m, d)
    print(f"  {label}: largest joint motion after 2 s without gravity or input {abs(d.qpos - q0).max():.2f} rad")
    for (a, b), dist in pairs.items():
        print(f"    {a} - {b}: {-1000 * dist:.1f} mm")
    return pairs


for path in sys.argv[1:]:
    print(path)
    pairs = check(mujoco.MjModel.from_xml_path(path), "as shipped")
    # Proposed fix: put the palm geoms in a named static body and exclude the overlapping pairs.
    s = mujoco.MjSpec.from_file(path)
    palm = s.worldbody.add_body(name="palm")
    for g in list(s.worldbody.geoms):
        palm.add_geom(type=g.type, meshname=g.meshname, pos=g.pos, quat=g.quat)
        s.delete(g)
    for a, b in pairs:
        if "world" in (a, b):
            s.add_exclude(bodyname1="palm", bodyname2=b if a == "world" else a)
    check(s.compile(), "with excludes")
