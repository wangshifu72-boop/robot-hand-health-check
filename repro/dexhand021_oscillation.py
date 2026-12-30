"""Run from the root of a dexrobot_mujoco checkout: python repro.py"""
import mujoco
import numpy as np

PATH = "dexrobot_mujoco/models/dexhand021_right.xml"


def one_joint_at_a_time(armature):
    m = mujoco.MjModel.from_xml_path(PATH)
    m.dof_armature[:] += armature
    missed = 0
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        lo, hi = m.actuator_ctrlrange[a]
        for f in (0.25, 0.5, 0.75, 1.0):
            d = mujoco.MjData(m)
            d.ctrl[a] = f * hi
            while d.time < 0.8:
                mujoco.mj_step(m, d)
            missed += abs(d.qpos[m.jnt_qposadr[j]] - f * hi) > 0.1 * (hi - lo)
    print(f"armature {armature}: {missed} of {4 * m.nu} targets missed")


print("MuJoCo", mujoco.__version__)
one_joint_at_a_time(0)
one_joint_at_a_time(0.01)

m = mujoco.MjModel.from_xml_path(PATH)
d = mujoco.MjData(m)
d.ctrl[m.actuator("act_r_f_joint2_1").id] = 0.3
j = d.joint("r_f_joint2_1")
print("\nr_f_joint2_1, target 0.3 rad: position, velocity, actuator force")
for i in range(1000):
    mujoco.mj_step(m, d)
    if i >= 996:
        print(np.round([j.qpos[0], j.qvel[0], j.qfrc_actuator[0]], 4))
