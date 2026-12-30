# Reproducing the reported faults

All scripts need `mujoco` and `numpy`. The robosuite scripts need robosuite 1.5.2 with MuJoCo 3.3.0, because that release does not run on MuJoCo 4.x.

| Script | Run it from | Issue |
|---|---|---|
| `menagerie_leap_thumb.py` | root of a `mujoco_menagerie` checkout | [#426](https://github.com/google-deepmind/mujoco_menagerie/issues/426) |
| `menagerie_shadow_j3.py` | root of a `mujoco_menagerie` checkout | [#427](https://github.com/google-deepmind/mujoco_menagerie/issues/427) |
| `tesollo_overlap.py model.xml [...]` | anywhere | [#6](https://github.com/tesollodelto/tesollo_model/issues/6) |
| `dexhand021_oscillation.py` | root of a `dexrobot_mujoco` checkout; use MuJoCo 4.x, then 3.17.0 to compare | [#4](https://github.com/DexRobot/dexrobot_mujoco/issues/4) |
| `brainco_converter_mass.py` | root of a `brainco-description` checkout; it writes `zz_*.xml` files there | [#8](https://github.com/BrainCoTech/brainco-description/issues/8) |
| `robosuite_gr1_osc.py`, `robosuite_gr1_fingers.py`, `robosuite_gr1_whole_body.py` | anywhere; the last one also needs `mink` and `robosuite/examples/third_party_controller` on `PYTHONPATH` | [#902](https://github.com/ARISE-Initiative/robosuite/issues/902) |
| `urdf_merge_check.py model.xml model.urdf` | anywhere; needs only `numpy` | [#5](https://github.com/BoosterRobotics/booster_assets/issues/5) |

For the Unitree Dex5-S ([#164](https://github.com/unitreerobotics/unitree_ros/issues/164)), load the file with MuJoCo 3.17 or newer:

```
python -c "import mujoco; mujoco.MjModel.from_xml_path('robots/dexterous_hand_description/dex5_s/dex5s_left.urdf')"
```
