# Arm dimensions: reconciling 0.634 m and 0.663 m (item 1d, Dec 14 run)

Branch p1d-arm-dims (worktree ot-p1d). Read-only for src/ and config: nothing there was changed. Kinematics only; one MuJoCo model load (through run_capped, CAP_GB=4), no stepping.

## Headline

- The two numbers are different quantities, and neither is the arm's maximum reach.
- **0.634 m was wrong as a maximum reach.** It is the sum of two pose-specific lengths (shoulder to elbow at the zero pose, elbow to tool point at the home pose). It understates the kinematic maximum by 111 mm.
- **0.663 m is a correct number with the wrong label.** It is the farthest *good labelled grasp* (computed here: 0.6626 m), not an arm dimension. The labelled grasps stop near the stance sampler's own reach limit (0.6654 m).
- The arm's real maximum reach to the pad centre under the grasp rules (level side grasp, joint margin 10 deg) is **745.3 mm**. The reach maps agree: their farthest reached voxel centre is 745.2 mm (left_bin3).

## Sources of the two numbers

| number | where | what it is |
|---|---|---|
| 0.634 m | data/stance_score/arm_model.json (`upper_len` + `fore_len`), written by experiments/stance_score_arm_model.py; design_plan.md line 1148 ("Maximum reach about 0.634 m"); docs/reports/20261209_1331_stance_score_followup.md | upper_len 238.08 mm (shoulder mount to elbow joint, zero pose) + fore_len 396.06 mm (elbow joint to tool point, home pose) = 634.13 mm |
| 0.663 m | src/task_config.py line 989 `arm_max_reach_m` (M515, PROVISIONAL): "the farthest grasp the exact IK reached in the labelled data" | max over the 639 good labelled stances of the distance from the left shoulder to the grasp point (experiments/arm_dimensions_labels.py): 662.6 mm |

No other 0.634 or 0.663 figure in docs/ or experiments/ is an independent measurement. The others are copies of these two (for example M507, M515, M517/M522, sampler_r_max_m 0.6654 at M300, and the docs/reports listed above).

## Reference points (what each number measures)

- Shoulder: the link0 origin ("mount"), torso frame, which is the point the reach rules use (src/arm_kinematics.shoulder_origin). The pan joint (joint1, z axis) sits 62.5 mm above it; the pitch joint (joint2) is a further 67.1 mm up the chain.
- Tool point = openarm_left_hand_tcp (83.5 mm past the hand body). The pad centre is 2.5 mm beyond the tool point along the approach axis (GRASP_MAP_CFG via src/gripper_geometry: (0.0002, 0, 0.0025) m).
- 0.634 m: the mount to the tool point at a zero pose, split into two pieces. Its tool point is not the pad, and its two pieces are not measured at the same pose.
- 0.663 m: the mount to the grasp point (pad centre) of labelled grasps.

## Kinematic maxima (this run)

Sampled 1M joint vectors per case, then SLSQP from the 30 best starts. Chain FK agrees with MuJoCo FK to 3e-16 m.

| reference to target | model limits (mm) | grasp rules (mm) |
|---|---|---|
| link0 (mount) to pad centre | **747.0** | **745.3** |
| link0 (mount) to tool point | 744.5 | 742.8 |
| link0 to wrist (joint6) | 560.1 | 557.9 |
| pan joint1 to pad centre | 684.5 | 682.8 |
| pitch joint2 to pad centre | 626.6 | 626.5 |

- "Grasp rules" = joint limits shrunk by joint_margin_deg (10 deg), and approach and closing axes within level_deg (5 deg) of horizontal (src/grasp_rules.py). At the grasp-rule maximum the approach axis is 0.5 deg from horizontal and the closing axis 3.2 deg.
- The unconstrained maximum (747.0 mm) is not a side grasp: its closing axis is 59 deg from horizontal. It is shown for the kinematic limit only.
- The maximum is not a single pose. Two different joint vectors reached 747.0 mm in two runs (joint1, joint3 and joint5 trade off).

## Link-by-link offsets

Rigid body offsets from models/robot/combined_robot.xml (pose independent), in mm: link1 62.5; link2 67.1; link3 72.8; link4 (elbow) 156.9; link5 100.6; link6 (wrist) 126.2; link7 37.5; hand 102.5; tool point 83.5. The path length of the rigid chain from the mount to the tool point is 809.6 mm (62.5 + 67.1 + 72.8 + 156.9 + 100.6 + 126.2 + 37.5 + 186.0).

At the grasp-rule maximum (joint vector q = [-2.153, -1.656, 1.396, 0.175, -0.758, 0.059, 0.068] rad):

| leg | mm |
|---|---|
| mount to elbow (joint4) | 343.8 |
| elbow to pad centre | 405.3 |
| mount to pad centre | 745.3 |
| sum of the two legs | 749.1 (3.8 mm more than the straight distance: the elbow is not on the line) |
| wrist (joint6) to pad centre | 194.6 |

So the arm is never a straight rod: the lateral offsets (about 30 to 38 mm at joints 2, 3, 6 and 7) and the elbow bend mean the reach is less than the path length (809.6 mm) and not equal to any sum of two legs.

## Why 0.634 is wrong (and why it is close to a zero-pose number)

1. The upper-arm term is the elbow position at the zero pose: 238.1 mm. At the maximum pose the same mount-to-elbow distance is 343.8 mm. A segment that changes by 106 mm between two poses is not a link length.
2. The forearm term is the elbow-to-tool-point distance at the home pose: 396.1 mm. At the maximum pose it is 403.2 mm to the tool point (405.3 mm to the pad).
3. The sum 634.1 mm happens to equal the mount-to-tool-point distance at the zero pose (634.0 mm), because the zero pose is nearly collinear. That is a coincidence of pose, not a reach.
4. The result is 111 mm short of the 745.3 mm pad-centre maximum, and it uses the tool point, not the pad.

## Why 0.663 is correct as a number but is not a reach

- Computed here from the 898 set C labels (experiments/arm_dimensions_labels.py; the shoulder height was checked against each record's own `height` field, 898 of 898 exact): the farthest good grasp is 0.66258 m; the farthest of all records with a grasp is 0.67015 m.
- Seven records (none good) lie beyond the sampler's r_max of 0.6654 m, so the cap is not strict in the pool. Zero good records lie beyond it. The step that admits those seven was not read.
- The reach maps (data/reach_map_ext, the maps the stance score reads; experiments/arm_dimensions_maps.py) reach 745.2 mm (voxel centre, left_bin3, 5 mm voxels, so each cell can reach at most 4.3 mm further). The maps include the collision filter against the other arm and the bench.
- So the good labelled grasps stop at about the sampler's limit, while the arm reaches about 0.745 m under the same grasp rules. The 0.663 m limit comes from the pool of stances, not from the arm.

## Consequences in the code (not changed here)

- The hard max-reach rule (arm_max_reach_m 0.663 m, M515) and the over-extension limit (0.95 x 0.663 = 0.630 m, M522) reject targets that the arm reaches.
- The elbow term in src/stance_score.py elbow_terms calls elbow_circle(shoulder, pt, upper_len, fore_len), which returns "out of reach" when the target is beyond upper_len + fore_len = 0.634 m. So the elbow rule also rejects targets out to 0.745 m. The elbow model's two lengths are pose-dependent (see above), so the elbow circle itself is an approximation.
- The sampler's r_max (0.6654 m, M300) is a limit on stance sampling and is the likely cap of the labelled pool.

## Needs a decision (David)

1. The max-reach number. Options:
   a. Keep 0.663 m (the labelled-data maximum), and label it as a pool limit, not an arm dimension.
   b. Use the kinematic / reach-map limit under the grasp rules, about 0.745 m (pad centre, joint margin 10 deg, level grasp, collision-filtered by the maps). This moves M507, M515, M517/M522 and their 0.95 factor (0.708 m), and may change the stance results.
   c. Another value, with the reason written down.
   The PROVISIONAL 0.663 m is kept in the code until you choose.
2. The elbow term's two lengths. Options: keep the 2-link approximation with zero-pose and home-pose lengths (as now), or redefine the lengths with a stated pose, or use the full joint solution. A choice affects the elbow rule's pass/fail set.
3. The sampler r_max (0.6654 m, M300) and its role in the labelled pool: keep, or raise to the new max reach.

Nothing was chosen. No src/ or config value was changed.

## Runs and files

- experiments/arm_dimensions_check.py (commit 4f81cfc): kinematics from the generated model. Log data/logs/arm_dimensions_v2_20261214_153454.log (exit 0; peak RSS 2.2 GB). Output data/arm_dimensions/arm_dimensions.json (git-ignored). A first version of the same script was run once (log data/logs/arm_dimensions_20261214_151500.log); its pad maximum (747.00 mm) matches the v2 unconstrained maximum.
- experiments/arm_dimensions_maps.py: numpy only. Output data/arm_dimensions/maps_reach.json.
- experiments/arm_dimensions_labels.py: numpy only. Output data/arm_dimensions/labels_reach.json.
- Not run: no stance, sim or physics run; the collision status of the grasp-rule maximum pose was not checked separately (the reach maps' collision filter covers it).
- Not done: fingertip (finger pad outer edge) distances; a full-range upper-arm length; a re-derivation of the 0.663 from the grasp point field of the labelled records beyond the 898 records; any change to docs/design_plan.md, docs/mpvi_decisions.md or docs/progress.md (the item restricts writes to experiments/ and this report).
- Fingertip bound (not computed exactly): the finger pads are 41.4 mm off the pad centre across the closing axis; at the reach distance 745 mm that adds at most about 1.1 mm.
