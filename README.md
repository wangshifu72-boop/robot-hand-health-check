# Robot-hand model health check

Public simulation models of robot hands can load without a warning and still give wrong results. This repository records a check of 15 hand models in MuJoCo, plus a shorter check of files from more makers. It lists what passed as well as what failed.

- [Full table](docs/health_table.md): every hand, every check
- [Report (PDF, 6 pages)](docs/report/report.pdf): methods, faults, effect on experiments, limits
- [Sources](docs/SOURCES.md): the exact commits that were checked
- [`repro/`](repro/README.md): scripts for the reported faults

## Reported faults

| Model | Fault | Issue |
|---|---|---|
| LEAP Hand (Menagerie) | two thumb joint ranges are on the wrong joints; the left thumb's `th_axl` turns the wrong way | [mujoco_menagerie #426](https://github.com/google-deepmind/mujoco_menagerie/issues/426) |
| Shadow Hand (Menagerie) | four fingers stop 11 to 13° short of 90° | [mujoco_menagerie #427](https://github.com/google-deepmind/mujoco_menagerie/issues/427) |
| DG-5F, DG-3F (Tesollo) | finger bases start inside the palm's collision hull, so the joints move without any input | [tesollo_model #6](https://github.com/tesollodelto/tesollo_model/issues/6), reproduced by the maker; fix proposed in [#7](https://github.com/tesollodelto/tesollo_model/pull/7) |
| DexHand021 (DexRobot) | joints oscillate and miss targets on MuJoCo 4.x | [dexrobot_mujoco #4](https://github.com/DexRobot/dexrobot_mujoco/issues/4) |
| Fourier hand (robosuite) | right hand 6.0 kg, left hand 1.2 kg | [robosuite #902](https://github.com/ARISE-Initiative/robosuite/issues/902) |
| Revo 3 (BrainCo) | the URDF converter adds about 1.2 kg | [brainco-description #8](https://github.com/BrainCoTech/brainco-description/issues/8) |
| Dex5-S left (Unitree) | recent MuJoCo versions refuse to load the URDF | [unitree_ros #164](https://github.com/unitreerobotics/unitree_ros/issues/164) |
| Several Unitree robots | URDF and MJCF of the same robot disagree: finger coupling, torque limits, masses | [unitree_ros #165](https://github.com/unitreerobotics/unitree_ros/issues/165) |
| T2 with hands or grippers (Booster) | the wrist centre of mass is 23 to 134 mm off, left behind by a URDF import bug in MuJoCo 3.3.3 to 3.10.0 | [booster_assets #5](https://github.com/BoosterRobotics/booster_assets/issues/5); fix proposed in [#6](https://github.com/BoosterRobotics/booster_assets/pull/6) |

Status on 31 December 2026. The table and report also describe faults that have not been reported yet.

## What this does not show

- Everything is simulation. No model was compared with a real hand.
- "Pass" means that these checks found nothing. It does not mean that the model is accurate.
- The results hold for the listed commits only.

## Check a model yourself

```
pip install -r requirements.txt
python scripts/scan.py path/to/model.xml out.json
python scripts/summ.py out.json
```

`scan.py` covers what existing checkers do not: whether each actuator can move its joint through the full range, how far joints pass their limits, and what changes when the palm is fixed to the world. `mjcf_vs_urdf.py model.xml model.urdf` compares two files of the same robot joint by joint, and `gyration.py` finds masses that do not fit their inertia. For overlaps and general model quality, use [robocad-check](https://github.com/satyamdas03/robocad-check), [mjcf-doctor](https://github.com/hm1399/mjcf-doctor) and [jointsweep](https://github.com/cine1052rene/jointsweep) as well.

`results/` has the raw output for each MuJoCo version. The other files in `scripts/` were written for single questions in the report and expect the folder layout in `docs/SOURCES.md`.

## Corrections

If a result is wrong or a model has been fixed, please open an issue.

The checks, scripts and text were produced with an AI assistant (Claude). The code is under the MIT licence. No third-party model files are included.
