---
title: "A health check of public robot-hand models in MuJoCo"
---

<p class="meta">Technical report, 31 December 2026. Haichuan Ding. The checks, scripts and text were produced with an AI assistant (Claude).</p>

## Summary

Many robot-learning results rest on public simulation models of robot hands. A model can load without an error or warning and still behave differently from the hand it describes. We checked 15 public hand models in MuJoCo for faults of this kind, and then ran a shorter check on a second batch of files.

- **Six models have at least one fault worth reporting to their maintainers.** They are the Shadow Hand, the LEAP Hand and the Shadow DEX-EE in MuJoCo Menagerie, the Tesollo DG-5F and DG-3F, and the DexHand021.
- **The faults are of five kinds:** collision shapes that block a joint before its limit, joint ranges copied to the wrong joint, overlapping parts that push the joints at rest, missing or wrong physical limits and masses, and control gains that became unstable with a newer MuJoCo version.
- **The effect on an experiment varies.** One Shadow Hand fault stops the fingers 11 to 13 degrees short but changes the pull-out force in a grasp test by only about 2 %. On the DexHand021, 25 of 80 simple position targets are missed on MuJoCo 4.x.
- **The second batch added four faults:** a hand that weighs five times as much as its twin, a converter that adds 1.2 kg to a hand, a file that newer MuJoCo versions refuse to load, and wrong wrist inertias left behind by an old MuJoCo import bug (Section 4).
- **Nine of the 15 models had no fault we would report.** Two of them get stuck finger joints if the user fixes the palm to the world, and one has almost no collision shapes and could not be tested for contact.

All results are from simulation. We did not compare any model with a real hand. Most of the faults have been reported to the maintainers: mujoco_menagerie issues 426 and 427, tesollo_model issue 6, dexrobot_mujoco issue 4, robosuite issue 902, brainco-description issue 8, unitree_ros issues 164 and 165, and booster_assets issue 5. Tesollo has reproduced its fault on all 13 files. The other maintainers had not replied when this was written, and two patches have been submitted (tesollo_model pull request 7 and booster_assets pull request 6).

## 1. What we checked

We looked for public hand models that load in MuJoCo and have a clear licence. We left out two hands because we found no licence for them. For each model we ran six checks:

1. **Rest.** Do any parts overlap at the default pose, and do the joints stay still?
2. **Fixed palm.** Does this change if the wrist or the free base joint is removed? MuJoCo ignores contact between a body and its parent, but not if the parent is fixed to the world. Users often mount a hand this way.
3. **Travel.** Can each actuator, with its own force limit, drive its joint through the nominal range? We ran this with and without contacts to separate blocked joints from weak ones. A side-swing joint that is stopped by the next finger is normal and was not counted.
4. **Limits.** How far does a joint go past its limit when it is pushed with the actuator's full force?
5. **Mass and force.** Do they agree with the maker's web page or URDF?
6. **Versions.** Do the results change between MuJoCo 3.5.0, 3.9.0, 3.17.0, 4.0.1 and 4.2.0?

For most models with a left and a right hand, we also compared the two as mirror images.

**Existing tools.** We also ran three open-source checkers on every model: robocad-check, mjcf-doctor and jointsweep. Section 5 says which faults they found.

**Review.** Every suspected fault went to a separate AI agent that had not taken part in finding it. It was asked to refute the claim with its own code. This changed several claims, and we dropped some. For example, we first said that the Allegro Hand's joint limits were too soft, but in-range commands never pushed a joint more than 0.12 rad past its limit. These agents used the same kind of AI model as the main work, so this is not an independent human review.

## 2. Results

| Hand | At rest | Palm fixed to world | Travel and control | Mass and force | Outcome |
|---|---|---|---|---|---|
| Shadow Hand (Menagerie) | pass | 4 overlaps, joints stuck | **J3 stops at 77 to 79° of 90°** | mass not comparable | report |
| LEAP Hand (Menagerie) | pass | same | **thumb ranges and direction wrong** | **no torque limit** | report (2) |
| Shadow DEX-EE (Menagerie) | **8 overlaps, 8 mm** | same | pass | not verified | report, small effect |
| Tesollo DG-5F (M and S) | **6 to 7 overlaps, 31 mm** | same | **joints move by themselves** | URDF agrees | report |
| Tesollo DG-3F-M | **6 overlaps, 21 mm** | same | **joints move by themselves** | URDF about 10 % light | report |
| DexHand021 (DexRobot) | pass | same | **oscillates on MuJoCo 4.x** | **base mass wrong** | report (2) |
| ORCA v2 | pass | 5 overlaps, joints stuck | pass | not verified | pass, note |
| Ability Hand (PSYONIC) | pass | 5 overlaps, targets missed | pass | mass agrees | pass, note |
| Allegro (Menagerie) | pass | same | pass | no force limit | pass, note |
| Sharpa Wave (Menagerie) | pass | same | pass | mass agrees | pass |
| Aero Hand Open (Menagerie) | pass | same | pass | not verified | pass |
| Wuji Hand 2.3 | pass | same | pass | not verified | pass |
| Linker L30 | pass | pass | pass | not verified | pass |
| Linker L20 Lite | pass | same | pass | maker says not yet verified | pass, note |
| Amazing Hand (Pollen) | not testable | not testable | pass without contact | base has no mass | not a dynamics model |

"Same" means that the palm is already fixed to the world in the file as shipped. "Not verified" means that we could not read a figure on the maker's own page. The full table, with numbers for each check, is in `docs/health_table.md`.

## 3. The faults

### 3.1 Shadow Hand: four fingers cannot bend to 90 degrees

The base joints J3 of the four fingers have a range up to 90 degrees. With the target at 90 degrees, FFJ3, MFJ3 and RFJ3 stop at 79 degrees and LFJ3 at 77 degrees. The finger's collision capsule is pressing on a collision box in the palm. The capsule has a radius of 9 mm, and the joint axis is only 7.8 to 8.0 mm above the box. The maker's own model uses a radius of 7 mm. Six poses in the model's own keyframe file, such as "close hand", have the same overlap.

Lowering the top of three palm boxes by 1.1 mm and of the little finger's palm box by 1.3 mm lets all four joints reach 90 degrees without contact.

*Effect.* We ran 400 paired grasps of a cylinder with the original and the patched model. The mean pull-out force rose from 20.0 N to 20.5 N (difference 0.45 N, 95 % interval 0.29 to 0.62). A second run with 400 new grasps per object gave +0.67 N for a cylinder, +1.14 N for a ball and +0.11 N for a box. These changes are small. The fault matters more for tasks that need a full fist or that compare joint angles with a real hand.

*If the wrist is removed.* The knuckles then start 0.3 to 1.0 mm inside the palm. The little finger's palm joint is stuck on every version we tried. The side-swing joints of the other three fingers are stuck from MuJoCo 3.17 on. Four contact exclusions in the user's modified copy fix this.

### 3.2 LEAP Hand: two thumb ranges are on the wrong joints, and the left thumb turns the wrong way

On both hands, the joint `th_axl` has the range that belongs to `th_cmc`, and `th_mcp` has the range that belongs to `th_axl`. The source URDF and the maker's Python library agree with each other and differ from the model.

| Joint | Source URDF (rad) | Model (rad) |
|---|---|---|
| `th_cmc` | -0.349 to 2.094 | -0.349 to 2.094 |
| `th_axl` | -0.47 to 2.443 | -0.349 to 2.094 |
| `th_mcp` | -1.20 to 1.90 | -0.47 to 2.443 |

On the left hand, `th_axl` also turns in the opposite sense to the right hand, but it has the right hand's range. The left thumb mirrors the right one, to within 1.5 mm, only if the sign of this joint is reversed.

*Effect.* We sampled random poses within the joint ranges and counted those with the thumb tip within 50 mm of a fingertip. For the index, middle and ring fingers, the shares on the left hand are 1.28, 0.76 and 0.29 %. After the fix they are 1.91, 1.82 and 1.05 %, close to the right hand. The gain comes from the direction, not from the shifted ranges. 

The fix does not make grasps stronger in general. We ran 400 paired grasps per object with the left hand. The thumb command had the sign that closes the thumb on each model.

| Object | Mean pull-out force, shipped and fixed (N) | Difference, 95 % interval (N) | Failed grasps | Trials that change by more than 20 % |
|---|---|---|---|---|
| Cylinder | 22.0, 21.8 | -0.1 (-1.3 to 1.0) | 23 %, 29 % | 49 % |
| Ball | 14.5, 11.9 | -2.6 (-3.9 to -1.3) | 20 %, 42 % | 67 % |
| Box | 10.7, 11.7 | +1.0 (-0.1 to 2.0) | 64 %, 64 % | 23 % |

So the fault changes many single results, in a direction that depends on the object. The closing command was not tuned for either model. On the right hand, these grasps do not use the part of the range that changes, and the results are identical.

*Spread.* We looked at 12 files in nine other public repositories that contain a copy of this model. Ten have the same two ranges. One has the same ranges shifted by a constant. One has already changed the direction on the left hand.

### 3.3 LEAP Hand: no torque limit

The LEAP actuators have no force limit. A single in-range command can produce more than 7 N·m. The motor's stall torque is 0.93 N·m at 5 V, and the source URDF gives 0.95 N·m. When the simulated hand closes on a fixed cylinder, the summed contact force is 427 to 1104 N. With a limit of 0.95 N·m it is 145 to 208 N. The limit did not change the pull-out force measurably (0.6 N, 95 % interval -0.7 to 2.0, 200 paired trials).

The original author removed the limit on purpose, because of "weird interactions" with the actuators. We tested an actuator-level limit on three MuJoCo versions and saw no new oscillation.

### 3.4 Tesollo DG-5F and DG-3F: the joints move by themselves

All 13 MuJoCo files in this repository have the same fault. MuJoCo collides with the convex hull of each mesh. The hull of the palm covers the places where the fingers are attached, so the finger bases start 19 to 31 mm inside it. With no gravity and no command, the joints move by 1.6 to 3.9 rad within two seconds. The meshes themselves do not appear to intersect.

Putting the palm in its own named body and excluding the overlapping pairs removed the contacts at the default pose and the motion in all 13 files. The motion also appears when the hand is attached to a moving body (0.9 to 2.7 rad in the six files tested). We have submitted this fix as pull request 7. Splitting the palm mesh into convex pieces would be cleaner, because it keeps the real contact between the palm and the second finger links.

### 3.5 DexHand021: oscillation on MuJoCo 4.x

The actuators have a very high damping gain (`kv=50`) on links with inertias of 5e-6 to 1.4e-4 kg·m². This is stable only if the integrator treats the damping implicitly. A change to MuJoCo of 2 November 2026 stops doing that while a joint is at its force limit. The behaviour is discussed in MuJoCo issue 4062, which was open when we checked. The joint then flips between about +8 and -8 rad/s on every step and hardly moves (Figure 1).

![](fig1.svg)

<p class="cap"><b>Figure 1.</b> Joint <code>r_f_joint2_1</code> of the DexHand021 after a step command to 0.3 rad. The model file is the same in both runs. On MuJoCo 4.2.0 the joint stays below 0.01 rad.</p>

We sent each of the 20 joints to 25, 50, 75 and 100 % of its range. On MuJoCo 3.17.0, 1 of 80 targets was missed. On 4.0.1 and 4.2.0, 25 of 80 were missed. There was no warning. Slow ramps of 0.05 s or longer did not cause the oscillation.

Adding an armature of 0.01 kg·m² removes all 25 misses and changes the behaviour on 3.17.0 only slightly. It does not stop an oscillation that has already started; that takes about 0.025 kg·m² at the default 1 ms step and 0.05 at 2 ms. These values were chosen for stability and are not measured properties of the motor.

### 3.6 DexHand021: wrong base mass

The model has a mass of 2.46 kg for the left hand and 1.59 kg for the right. The URDF gives 1.01 kg for both. When MuJoCo imports the URDF, it merges the root link into the world and its mass is lost. The conversion script then creates a new base without a mass, and MuJoCo fills it in from the volume of the meshes. This has no effect while the base is fixed, but an arm that carries the hand has the wrong load.

### 3.7 Shadow DEX-EE: overlapping fingers at the default pose

At the default pose the three fingers overlap by up to 8.0 mm, and there is no keyframe that avoids it. The fingers are pushed apart by about 0.07 rad within 0.1 s. The effect is small. A `home` keyframe with one joint of each finger at -0.5 rad has no contacts and stays still for 10 s.

## 4. Second batch: other makers and widely used copies

Here we mainly compared files that should agree: the left hand with the right, a MuJoCo file with its URDF, and a copy with its source. We did not run all six checks.

**Fourier hand in robosuite.** The right hand weighs 6.0 kg and the left hand 1.2 kg. These are the default hands of robosuite's GR1 robots. Each of the 12 collision shapes has a fixed mass, 0.5 kg on the right and 0.1 kg on the left. Both were 0.1 kg when the hands were added, and a later commit changed only the right one. The maker gives 515 g for the hand. In the initial pose, the right shoulder-pitch and elbow joints carry about 3.5 times the gravity torque of the left ones. The arm motion does not show the fault, because the controllers use the model's own mass: with the default whole-body controller, both hands reach a target to within about 1 mm.

**BrainCo Revo 3.** The maker's script that converts URDF to MuJoCo files turns a hand of 1.105 kg into one of about 2.3 kg. Several links have no inertial data, so MuJoCo gives them a mass from the volume of their meshes. The published MuJoCo file has a milder form of the fault (1.665 kg, of which 0.038 kg is a documented correction), and its finger joint inertias are 26 to 47 % too high. A two-line change to the script makes the mass equal to that of the URDF for all 15 files we converted.

**Unitree Dex5-S.** MuJoCo 3.17 and later refuse to load the left-hand URDF. One 0.7 g link has an inertia that no rigid body can have, probably because of rounding.

**Shadow Hand in Gymnasium-Robotics, with the wrist joints removed.** The file as shipped passes. If a user removes the two wrist joints, the thumb base starts 3.1 mm inside the palm. On MuJoCo 3.9.0, 11 of 73 runs then diverge, one of them with no command at all. On 3.17.0, 4.0.1 and 4.2.0 nothing diverges, but peak joint speeds are about four times higher (37 instead of 10 rad/s). Excluding contact between the palm and the thumb base removes both effects on all versions we tested.

**Unitree URDF and MuJoCo files.** Several files of the same robot disagree, mostly because a later commit changed only the URDF. The G1 ankle and waist torque limits are 50 N·m in the MuJoCo files and 35 N·m in the URDFs. The H1 weighs 51.6 kg in one file and 59.3 kg in the other. On the H1 and H1_2 with hands, 12 finger joints follow other joints in the URDF but have their own motors in the MuJoCo file. One B2 URDF has a head of 100 kg. We do not know which values are right in every case.

**MuJoCo file against URDF.** We compared 11 groups of hands with the maker's URDF, joint by joint. The Linker files are identical for all moving links, the Wuji files nearly so, and the Shadow Hand in Menagerie matches the maker's kinematics, ranges and masses. The remaining differences are small and are listed in `docs/health_table.md`.

**Wrong inertias left behind by an old URDF import.** MuJoCo 3.3.3 to 3.10.0 merged links attached by fixed joints into their parent with the wrong centre of mass when it imported a URDF. MuJoCo has fixed this, but files exported before the fix keep the wrong numbers. We compared published MuJoCo files with the URDF as a faulty and as a fixed version imports it. The four Booster T2 files with a hand or gripper match the faulty import exactly: the centre of mass at the wrist is 23 to 134 mm off. The gravity torque there is wrong by up to 0.42 N·m, close to the whole gravity load but small next to the 22 N·m joint limit. The Unitree H2 has the same fault at the wrist (50 and 61 mm), and all Tesollo files have it at the fingertips (2 to 14 mm). `repro/urdf_merge_check.py` checks any pair of files.

**Smaller points.** In dex-urdf and ManiSkill, the finger inertias of the Ability Hand are 100 times the maker's 2023 values. This looks like a deliberate change for stability, but it is not documented. It has no visible effect with a stiff position controller and a clear one with a weak controller.

## 5. What existing tools find

This section covers the first 15 models.


| Fault | robocad-check | mjcf-doctor | jointsweep |
|---|---|---|---|
| Shadow Hand J3 stops short | no | no | no |
| Shadow Hand stuck without wrist | no | only on a file with the wrist already removed | no |
| LEAP thumb ranges and direction | no | no | no |
| LEAP has no torque limit | **yes** | no | no |
| Tesollo overlap and motion | no | **yes** | **yes** |
| DexHand021 oscillation | hint: mass ratio may cause jitter | no | no |
| DexHand021 base mass | hint: mass ratio | no | no |
| DEX-EE overlap | no | **yes** | **yes** |

Three of the eight faults are found directly by an existing tool, so those tools are worth running on every model. The others needed one of three things that these tools do not do:

- compare the model with its source, joint by joint, and the left hand with the right (this also found most of the second batch);
- command each joint to its limit with its own actuator and compare the angle reached with the target;
- repeat the same test on more than one MuJoCo version.

## 6. Limits of this work

- **Simulation only.** We do not know how much any fault changes the transfer to a real hand.
- **Narrow grasp test.** The grasps used a cylinder, a ball and a box, each pulled out of the hand after a fixed closing command. The torque-limit test used the cylinder only. Learned controllers may react differently.
- **Maker data.** For several hands we could not read a mass or torque on the maker's page. These are marked "not verified". Passing our checks does not mean that the mass is right.
- **Search for earlier reports.** We searched titles and descriptions of issues and pull requests, and used keyword search. We may have missed a report in a comment.
- **Tests of the patches.** The LEAP thumb, Shadow Hand and DEX-EE patches together pass the full model test suite of Menagerie, its format check and its licence check. The torque-limit patch was tested on the LEAP Hand only.
- **Versions.** Results are for the commits listed in `docs/SOURCES.md`. The models may have changed since.

## 7. Advice for users of hand models

1. Send every joint to both ends of its range before an experiment, and compare the angle reached with the target.
2. Run the model for two seconds without gravity or commands. Nothing should move.
3. If you remove a wrist or a free base, check for new contacts at the default pose.
4. Check that each actuator has a force limit, and that the total mass agrees with the maker's figure.
5. Record the MuJoCo version, and repeat a short test after an upgrade.
