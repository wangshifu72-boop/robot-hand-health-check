# Health check of 15 public robot-hand models in MuJoCo

Checked on 30 December 2026. Everything here is simulation. Nothing was compared with a real hand. Main results are from MuJoCo 4.2.0.

**How to read the columns**

- **Rest**: overlapping body pairs at the default pose, as shipped.
- **Fixed palm**: the same after the wrist or free base joint is removed, so that the palm is fixed to the world. "Same" means the palm is already fixed as shipped.
- **Travel**: can each actuator drive its joint through the nominal range? A side-swing joint that is stopped by a neighbouring finger is normal and is not counted.
- **Limits**: how far a joint goes past its limit when pushed with the actuator's full force. "Not judged" means the model sets no force limit, so there is no force to test with.
- **Mass**: model mass against the maker's own web page or URDF. "Not verified" means I could not read a figure on the maker's page.
- **Versions**: does the result change between MuJoCo 3.5.0, 3.9.0, 3.17.0, 4.0.1 and 4.2.0?

| Hand (source) | Rest | Fixed palm | Travel | Limits | Mass | Versions | Result |
|---|---|---|---|---|---|---|---|
| Shadow Hand E3M5, L+R (Menagerie) | pass | 4 pairs, 0.3 to 1.0 mm; LFJ5 stuck, FFJ4/MFJ4/RFJ4 stuck from 3.17 on | **FFJ3, MFJ3, RFJ3 stop at 79°, LFJ3 at 77°, instead of 90°** | up to 0.29 rad | 3.79 kg; maker 4.3 kg, parts included not stated | as shipped: same; fixed palm: differs | **Issue** |
| LEAP Hand, L+R (Menagerie) | pass | same | **th_axl and th_mcp ranges shifted by one joint; left th_axl turns the wrong way**; three PIP joints stop 0.08 rad short of their lower limit | not judged: **no force limit, above 7 N·m** | 0.74 kg, not verified | same | **2 issues** |
| Shadow DEX-EE (Menagerie) | **8 pairs, 8.0 mm; no home keyframe** | same | pass | 0.13 rad | 4.14 kg, not verified | small differences (F2/J1, 0.04 rad) | Issue, small effect |
| Allegro, L+R (Menagerie) | pass | same | pass | not judged: no force limit | 0.64 kg, not verified | same | Pass, with notes |
| Sharpa Wave, L+R (Menagerie) | pass | same | pass | 0.15 rad | 1.32 kg; maker 1.3 kg | same | Pass |
| Aero Hand Open, L+R (Menagerie) | pass | same | pass; one thumb command range is 0.1 rad wider than the joint range | not judged: no force limit | 0.45 kg, not verified | same | Pass |
| DG-5F-M, L+R, 4 files (Tesollo); the 8 DG-5F-S files overlap by 19 to 30 mm and behave the same on all five versions | **6 to 7 pairs, up to 31 mm** | same | **joints move 2 rad on their own; no actuators** | not tested, no actuators | URDF 1.77 kg; maker 1.763 kg; the MJCF palm has no body, so its total is not comparable | overlap same; motion differs | **Issue** |
| DG-3F-M (Tesollo) | **6 pairs, 20 to 21 mm** | same | **joints move 3.9 rad on their own; no actuators** | not tested, no actuators | URDF 1.00 kg; maker 1.114 kg | overlap same; motion differs | **Issue** |
| ORCA v2, L+R (ORCA) | pass | 5 pairs, 6 to 11 mm; thumb_cmc and four abductions stuck or nearly stuck | pass | 0.01 rad | 1.13 kg, not verified | as shipped: same | Pass as shipped; note for fixed-wrist use |
| Ability Hand, L+R (PSYONIC) | pass | 5 pairs, 13 to 16 mm; finger joints miss their targets | pass | not judged: no force limit | 0.487 kg; maker 0.490 kg | as shipped: same | Pass as shipped; note for fixed-base use |
| DexHand021, L+R (DexRobot) | pass | same | **25 of 80 step targets missed on 4.x: joints oscillate at the torque limit** | not judged | **2.46 kg left, 1.59 kg right; URDF 1.01 kg** | **3.17: 1 of 80 missed; 4.x: 25 of 80** | **2 issues** |
| Wuji Hand 2.3, L+R (Wuji) | pass | same | pass | 0.22 rad | 0.69 kg, not verified | same | Pass |
| Linker L30, L+R (Linker) | pass | pass | pass | not judged: no force limit | 1.27 kg, not verified | same | Pass |
| Linker L20 Lite, L+R (Linker) | pass | same | pass | not judged: no force limit | 0.19 kg left, 0.23 kg right, as in the maker's URDF | same | Pass; the maker states that its dynamics are not yet verified |
| Amazing Hand, L+R (Pollen) | cannot be tested: 1 of 167 geoms collides | cannot be tested | pass, without contacts | not judged: no force limit | 0.105 kg, base mass is zero; maker 400 g | same | Not a dynamics model; a request for a full simulation asset is open (#23) |

## Second batch: more makers and widely used copies

These got a shorter check, so the columns differ. A cell says "not run" where a check was skipped. Files without actuators have no travel or limit result.

| Hand (source) | Overlap at rest | Mass and inertia | Other | Result |
|---|---|---|---|---|
| BrainCo Revo 3, 21 DoF (BrainCo) | none | **Snapshot MJCF 1.665 kg, URDF 1.105 kg. The repository's converter gives 2.306 kg.** Links without `<inertial>` get mass from their meshes. Finger joint inertia is 26 to 47% too high in the snapshot | no actuators | **Issue** |
| BrainCo Revo 2 and Revo 3, 13 DoF (BrainCo) | URDFs only | converted mass equals URDF mass | not run | Pass for mass |
| Fourier 6-DoF hand, L+R (robosuite) | none on the assembled GR1; 10 to 15 mm if the hand is loaded alone | **right 6.0 kg, left 1.2 kg; maker 515 g** | default hands of the GR1 robots | **Issue** |
| Inspire hand, L+R (robosuite) | none | 1.3 kg on both sides, every link 0.1 kg, so not measured values | soft joint limits | Pass, with notes |
| Unitree Dex5-S, L+R (Unitree) | not run | **left URDF is rejected by MuJoCo 3.17 and later: impossible inertia on one link**; palm 0.212 kg left, 0.166 kg right | one left finger joint has 0.801 N·m, all its counterparts 1.02 | **Issue** |
| Unitree Dex5-1, L+R (Unitree) | not run | not run | 16 right-hand joints have zero effort | Already reported by others (unitree_ros #154) |
| Unitree Dex3-1 on G1 (Unitree and Menagerie) | none | not run | **thumb limit 0.724 rad in the MJCFs, 0.611 rad in the URDFs and on the product page** | Issue, small effect |
| Shadow Hand (Gymnasium-Robotics) | none; 3.1 mm at the thumb base if the wrist joints are removed, and THJ4 then stops at -0.78 instead of 1.05 rad | 5.0 kg | as shipped: same motion on 3.5.0, 3.9.0, 3.17.0 and 4.2.0. **Without the wrist joints, 11 of 73 test runs diverge on 3.9.0, even when the hand is only holding still.** Excluding contact between `palm` and `thbase` removes this on every version tested | Pass as shipped; note for fixed-wrist use |
| Ability Hand copies (dex-urdf, ManiSkill) | not run | **finger link inertias are 100 times the maker's old values, digit for digit.** Probably done on purpose for stability, but not documented | no visible effect with a stiff position drive; clear effect with a weak drive or none | Question to the maintainers |

## MJCF compared with the URDF of the same hand

`scripts/mjcf_vs_urdf.py` compares two files joint by joint: joint positions and axes at 30 random poses, ranges, force limits, moved mass, inertia and coupled joints.

| Hand | Compared with | Result |
|---|---|---|
| Linker L20 Lite, L25, L30, L6, O6, O30, L+R | maker's URDF | identical |
| Wuji Hand 2.3, L+R, also with cover and with glove | maker's URDF | identical |
| ORCA v2, L+R | maker's URDF | identical, except that the URDF effort limit is 100 N·m everywhere, probably a placeholder; the MJCF has 1 N·m |
| Sharpa Wave, L+R (maker and Menagerie) | maker's URDF | same kinematics and limits; thumb mass differs by 2 g; the palm is up to 6% lighter or heavier, depending on the mounting parts that are included |
| Shadow Hand E3M5, L+R (Menagerie) | maker's xacro | same kinematics, ranges and masses; most force limits are half of the URDF effort values |
| Allegro, L+R (Menagerie) | Allegro ROS URDF | same kinematics and ranges; that URDF has no masses |
| Aero Hand Open, L+R (Menagerie) | maker's current URDF | thumb joints up to 4 mm and 2° apart and masses differ; the two files come from different revisions |
| Ability Hand, L+R (PSYONIC) | maker's URDF | second finger joints start 2 to 5° further bent in the MJCF; thumb ranges 10 to 20° wider |
| DG-5F-M, DG-5F-S and DG-3F-M (Tesollo) | maker's URDF | same kinematics and masses; fingertip centre of mass 2 to 14 mm apart, from a wrong URDF import (see below); small effect |
| DexHand021, L+R (DexRobot) | maker's URDF | spread joints `joint2_1` and `joint4_1` reach 0.3 rad in the MJCF and 0.6 in the URDF; the MJCF was corrected on purpose |

**Unitree robots with hands.** The files of the same robot disagree in several places: finger joints that are coupled in the URDF have independent motors in the MJCF (H1, H1_2), the Dex3-1 thumb limit is 0.724 against 0.611 rad (G1), and the FTP hand base weighs 3.02 kg on the H1_2 and 0.62 kg on the G1. Robot-level differences are listed in [unitree_ros #165](https://github.com/unitreerobotics/unitree_ros/issues/165).

`scripts/gyration.py` looks for links whose mass and inertia do not fit together. It read 1239 URDF and MJCF files. Most hits are placeholder values in objects and grippers. The two worth reporting were the Unitree B2 head (100 kg) and the FTP hand above.

**Not checked, because no licence was found:** AgiBot OmniHand (`AgibotTech/agilink_omnihand_description`) and RobotEra XHand1 Pro (`roboterax/xhand1pro`).

## Wrong inertias left behind by an old URDF import

MuJoCo 3.3.3 to 3.10.0 merged the inertia of a link attached by a fixed joint into its parent wrongly when it imported a URDF. The mass was right, but the centre of mass was not. This was reported and fixed in MuJoCo itself ([#2982](https://github.com/google-deepmind/mujoco/issues/2982), [#3250](https://github.com/google-deepmind/mujoco/pull/3250), [#3559](https://github.com/google-deepmind/mujoco/issues/3559)). Our minimal test gives the right centre of mass on 3.3.2 and from 3.11.0 on, and the right inertia for rotated inertial frames from 3.14.0 on.

The fix does not repair MJCF files that were exported before it. We imported 951 URDF files with a faulty and a fixed version and looked for published MJCF bodies that match the faulty import and not the URDF. Of the files that we could pair with a URDF, these are affected:

| File | Body | Centre of mass off by | Reported |
|---|---|---|---|
| Booster T2 with JZ gripper, YS gripper, Revo 2 or Wuji hand | wrist with palm | 92 and 134, 49, 46, 23 and 32 mm | [booster_assets #5](https://github.com/BoosterRobotics/booster_assets/issues/5), fix proposed in [#6](https://github.com/BoosterRobotics/booster_assets/pull/6) |
| Unitree H2 (`H2_loop.xml`) | wrist with hand, L / R | 50 / 61 mm | [unitree_ros #165](https://github.com/unitreerobotics/unitree_ros/issues/165) |
| Unitree G1 in `amazon-far/holosoma`, retargeting copy only | wrist with rubber hand, L / R | 34 / 44 mm | no: used for poses, not forces; the copy for dynamics is right. This copy also counts the rubber hands twice (0.17 kg per arm) |
| Schunk hand in SPIDER, L+R | palm | 12 mm | no: small effect |
| DG-5F-M, DG-5F-S, DG-3F-M (Tesollo), all 13 files | fingertips | 2 to 14 mm | in [tesollo_model #7](https://github.com/tesollodelto/tesollo_model/pull/7) |
| Wuji Hand, L+R | fingertips | at most 0.5 mm | no: negligible |

On the Booster T2 the gravity torque at the wrist is off by up to 0.42 N·m. That is close to the whole gravity load there (0.47 N·m) but small next to the 22 N·m joint limit. It matters for gravity compensation and system identification, not for balance.

To check your own export, run `python repro/urdf_merge_check.py model.xml model.urdf`. It needs only NumPy.

## How to reproduce

Sources and commits are listed in `docs/SOURCES.md`. Put the models under `third_party/` as listed there, then run:

```
python scripts/scan.py <model.xml> out.json      # all generic checks for one model
python scripts/summ.py out.json                  # print what stands out
python scripts/vers.py                           # compare MuJoCo versions
python scripts/table_raw.py                      # raw numbers behind this table
```

The scripts for the reported faults are in `repro/`. `repro/README.md` says how to run each one and links to the issue.
