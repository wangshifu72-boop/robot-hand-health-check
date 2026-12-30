"""Run from the root of a mujoco_menagerie checkout: python repro.py"""
import itertools
import mujoco
import numpy as np

SOURCE = {  # dex-urdf leap_hand_right.urdf, joints 12-15
    "th_cmc": (-0.349, 2.094), "th_axl": (-0.47, 2.443), "th_mcp": (-1.20, 1.90), "th_ipl": (-1.34, 1.88)}
R, L = (mujoco.MjModel.from_xml_path(f"leap_hand/{s}_hand.xml") for s in ("right", "left"))

print("joint    source URDF        right_hand.xml     left_hand.xml")
for j, want in SOURCE.items():
    print(j, want, R.joint(j).range, L.joint(j).range)


def thumb(m, q):
    """Position of the distal thumb link's end (a collision box) in the palm frame."""
    d = mujoco.MjData(m)
    for j, v in zip(SOURCE, q):
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_kinematics(m, d)
    palm = d.body("palm")
    return (d.geom("th_ds_collision_2").xpos - palm.xpos) @ palm.xmat.reshape(3, 3)


Q = np.random.default_rng(0).uniform(-1, 1, (200, 4))
right = np.array([thumb(R, q) for q in Q]) * [1, -1, 1]  # mirror in the palm's xz plane
print("\nsigns of the left joints (cmc, axl, mcp, ipl) -> worst distance to the mirrored right thumb")
res = []
for signs in itertools.product((1, -1), repeat=4):
    diff = np.array([thumb(L, q * signs) for q in Q]) - right
    res.append((np.linalg.norm(diff - diff.mean(0), axis=1).max() * 1000, signs))
for e, s in sorted(res)[:3]:
    print(s, f"{e:.2f} mm")
