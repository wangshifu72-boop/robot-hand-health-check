"""Run from the root of a mujoco_menagerie checkout: python repro.py"""
import mujoco

for side in ("right", "left"):
    m = mujoco.MjModel.from_xml_path(f"shadow_hand/{side}_hand.xml")
    m.opt.gravity[:] = 0
    p = side[0] + "h_"
    print(side)
    for f in ("FF", "MF", "RF", "LF"):
        d = mujoco.MjData(m)
        d.ctrl[m.actuator(f"{p}A_{f}J3").id] = 1.5708
        while d.time < 1.5:
            mujoco.mj_step(m, d)
        hit = [" - ".join(m.body(m.geom_bodyid[g]).name for g in c.geom) for c in d.contact]
        print(f"  {f}J3: target 1.571, reached {d.joint(f'{p}{f}J3').qpos[0]:.3f} rad", hit)
