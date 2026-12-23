# Post-placement fixes: report (2026-12-21, branch postplace-fix)

## Summary in plain words
All three checkpoint-2 seeds finish with "success" (seed 2 used to fail at the pick). The release is now recognised from the gripper command, so a normal release is no longer logged as a drop (seeds 1 and 2: one grasp, one release, no drops). The camera housing is no longer treated as blocking the view, and the settle step fuses new looks into the hand-based position.
BUT the end positions in the table are NOT evidence that perception works after placement. The Opus review (below) and the logs show that after the release the fused estimate never changed in any seed: it is the hand's position at the release, and the place-check looks added no evidence (their distance from the estimate, about 83-87 mm in seeds 1 and 2, is outside the 3 sd match rule because the release puts the estimate at hand height, 8 cm above the beaker's base). So the horizontal end errors (5.0, 9.1, 11.8 mm) are how well the hand placed the beaker, the vertical error is 82-85 mm and the sd (5 mm) is falsely small. A second beaker object was created after the release in every seed.
Also new and not wanted: in seed 2 the new world-model rule put 27 looks of a beaker that truly stood on the hotplate onto the bench (the world model's supported_by was stale).
Built in part: Step 5 (surface chosen on every sighting) without the recompute on a surface change. Tie-to-the-stop not built (no shift above 1 mm).

## Needs a decision (David)
1. Release position: the release sets the estimate to the hand's position (robot_moves release branch), not to the beaker's base (pad + grasp offset). This leaves z about 8 cm too high and every later place look outside the 3 sd gate. Not changed (not asked).
2. The open point about viewpoints: set_position keeps the viewpoints, so same-viewpoint place looks can add nothing (seed 3's 79 place looks at 15 mm median added no evidence, probably this).
3. World-model rule: supported_by was stale in seed 2 (27 wrong looks). Should the world model's support rule rank above the estimate?
4. Margin m = 1 mm: the measured wobble was 0, so the value came from the sim's grip noise, not from the wobble. PROVISIONAL.
5. depth_min_clear_px = 50: a guess. PROVISIONAL.
6. Bench validity: the bench is now valid only if its own ray hit is outside the plate footprint (the old code used the bench whenever the plate hit was outside). A bench hit inside the footprint with the plate hit outside now gives no sighting.
7. Clear-pixel depth is also used while the beaker is held (the slip check), which the brief did not ask for; it may be linked to seed 3's slip loop.
8. Recompute of already-fused sightings on a surface change: not built.
9. Whether to rerun the image check with depth frames (harness change).

## Commits (branch postplace-fix, from diag-post-place faea6702; not pushed, not merged)
46821775 Step 1 (M989 amended); 7033de8a Step 2 (M992); 6994c8f1 Step 3 (M993); cc2f521f Step 5a (M994); 48fcf7e6 check 2 changed (approved by David, Dec 21) and test registered; progress commits 14adb543, 499a1130, 108ddbf3.

## Step 1: occluders
Removed shapes (task scene at its start pose, 54 robot shapes): exactly one, `eagle_cam_body_box` (box, centre (0.047, 0.0, 1.783), half sizes 0.0159 x 0.0184 x 0.0817 m). Containment alone removes the same one. Code: known_occluders.py:33 drop_camera_shapes, applied at source.py:718; config PERCEPTION_CFG camera_housing_geoms; row M989 amended.

## Step 2: gripper target (row M992)
File:line answer, before the change (commit 46821775): the grasp and release code did NOT read the target. source.py `_finger_from_sensors` returned the finger joint angle and the actuator effort only; robot_moves.py decided on travel, squeeze and pad (release by travel > travel0 + release_open_m, drops by squeeze/travel/camera). The target is the actuator command (`data.ctrl`), set at control_loop.py:670-672 and readable as robot_sensors.py:83-85 `commanded`.
Now: `_finger_from_sensors` (source.py:485) returns the target as a third value; robot_moves.py:79 `_target_of`, :167 `_push_may_start`, :186 (grasp needs target < travel - m), :252 (release = target > travel + m, tested first). The 5 mm opening test is only logged (note finger_opening_5mm). Hands without a target keep the old rules.
Margin m = 0.001 m, PROVISIONAL. How measured: the held hand's target in the seed 1-3 diagnostic logs (0.1 s rows) is constant: 0.0 for the closing hand, 0.044 for the open hand. Largest step-to-step change while holding 0.0 m at the log's 0.0001 m resolution (seed 1: 142 samples; seed 3: 60 short grasps). So the normal wobble is below 0.1 mm and cannot set m; 1 mm is the sim's grip noise. The open command is a step of 6.4 mm (target 0.0 to 0.044, fingers at 0.0376), far above m. The target is a finger travel in metres, not a 0-1 number as in the brief.
In the new runs the release was recognised by target in every seed (note release_by_target) and the 5 mm test never fired before it.

## Step 3: after a drop (row M993)
`fusion.reseed` (fusion.py:214) no longer resets anything: each resting look is fused as update() does (3 sd gate, else a look with reason unknown_sighting; same-viewpoint test fusion.py `_same_viewpoint`, so same-viewpoint looks count once). Depth only from clear pixels: clear_pixels.py (new), source.py:508 `_depth_sighting`, minimum clear pixels PERCEPTION_CFG depth_min_clear_px = 50, PROVISIONAL (a guess; not measured).
"Move the arm out of view before looking" (Dec 20 decision 3): only the REACTIVE part is built: a look blocked by the arm sets arm_to_safe_pose_requested (source.py:154, set at the end of `_judge_look`, taken at source.py:414 and orchestrator.py:416) and the look is retried once (M965, M964). A proactive move before a place check is NOT built here.
Open point: set_position keeps the viewpoints, so if the earlier looks came from the same camera pose as the resting looks, the resting looks add no evidence (unit test 4(c)). In seeds 1 and 2 the place looks were rejected by the 3 sd gate instead; in seed 3 this is the probable cause (not confirmed). The estimate did not move after the release in any seed.

## Step 4: camera-position uncertainty
 (read-only; proxy)
Localizer per-tick rows are NOT saved in the diagpp2 runs, so the proxy is the logged believed camera position minus true camera position (perception_log, one per frame); base-estimate shift moves it, joint sensing does not. "Wheels report no motion" proxy: cmd_twist = 0 over the whole interval and base x,y (episode_log) unchanged to <0.1 mm.
seed | stopped intervals | max change of camera error while stopped | >1 mm
1 | 310 | 0.563 mm (t 11.6-11.8 s, NAV: ARMS) | 0
2 | 150 | 0.563 mm (11.6-11.8, NAV: ARMS) | 0
3 | 284 | 0.549 mm (11.8-12.0, NAV: PEDESTAL) | 0
While driving: changes up to 39.5/28.3/14.3 mm per frame interval (motion, expected).
=> tie-to-the-stop NOT built. Caveat: proxy, 0.2 s frame spacing, hand-over/odometry not logged.
# Step 2 file:line answer (before the change, commit 46821775)
Current grasp/release code did not read the target: source.py:476-487 (_finger_from_sensors) returned finger joint angle + actuator effort only; robot_moves.py _free_tick grasp (~:155-170), release test :221 (travel > travel0 + release_open_m), drop :229-243 used travel/force only. Target = data.ctrl via robot_sensors.commanded (robot_sensors.py:83-85); the value is set at control_loop.py:670-672 (hold_qpos_targets[fing_act]).

Tie-to-the-stop NOT built (no shift above 1 mm). No decision row written for a built rule; the decision is recorded here and in docs/progress.md.

## Step 5: support surface (row M994)
Built: source.py:607 `_choose_support` (candidates hotplate, bench, floor; order: depth from clear pixels on every sighting, world model supported_by, nearest the estimate, old rule), :687 `_depth_support_score`; fusion.py:275 `mark_moved_by_surface`; sighting log keys surface, surface_rule, surface_scores, old_rule_surface.
NOT built: recomputing the already-fused sightings when the chosen surface changes.
Image-check count (the "77 looks"): in the vfpfix image-check run (3357 scored looks, beaker always on the bench, truth z 0.96) 77 looks took the plate path. I could NOT redo this offline: the image-check harness captures frames without depth and its world has no beaker entry, so rules 1 and 2 never run there and rule 3 has no object; the harness would give the old rule, i.e. the same 77. Rerunning it with depth needs a harness change, not made.
In the three new runs: looks with a surface choice 268 / 245 / 189 (seeds 1/2/3). Looks that changed surface against the old rule: 0 / 27 / 0. Bench-beaker looks put on the hotplate: 0 in all three (new and old rule alike; this scenario has few ambiguous looks). Rules used: world model 166/157/179, nearest estimate 91/76/9, depth 10/10/0, old rule 1/1/1. The depth rule moved no object to MOVED.

## Step 6: anti-aliasing check (no change)
 (check only; script ~/scratch/postplace_fix/aa_check.py, log data/logs/step6_aa_check.log in ot-pp-fix)
36 beaker placements on the bench (6 per distance x viewing-angle cell where feasible, default stance, working head pose), both renders of the SAME posed scene: normal (model offsamples 4, what a run uses) vs no-anti-aliasing (offsamples 0). 35 frames had a box in both (1 had none).
Edge difference of the segmentation box (before detector noise), px: all 140 edges: median 0.000, mean 0.171, max 1.000; 82.9 % of edges identical; per edge left/top/right/bottom median 0, max 1.0 each. Per frame, the largest edge difference: median 1.0, max 1.0 px. Beaker pixel count: the normal render has about 3.1 % fewer (median live/noaa 0.9692).


## Step 7: tests
Added experiments/perception_postplace_test.py (registered in run_tests.sh): 1 camera housing not an occluder; 2 release recognised from the target at the start of opening; 3 pressing with the target open is a push, not a grasp; 4 reseed keeps the hand-based estimate; 5 depth only from clear pixels; 6 settled height from the support surface. Exit codes, run by me: perception_postplace exit 0; perception_robot_moves exit 0; perception_detector exit 0; perception_visible_features exit 0; perception_known_occluders exit 0; perception_disagreement_log exit 0; perception_image_check exit 0; perception_no_peek exit 0; 
Perception off, bench scenario (CC_HEADLESS=1 cc_bench_scenarios.sh manual): `cmp` against ~/scratch/bias_diag/vfp_fix/bench_manual_main.csv: BYTE-IDENTICAL.
Existing test changed with David's approval (Dec 21): perception_robot_moves_test check 2. Original assertion: "2. the estimate is re-seeded from the resting sightings": np.allclose(o.estimate, base + [0, 0.05, 0], atol=1e-9). Check 2 had four assertions (a press does not count as resting; two in a row are not enough and a far one restarts the run; the third settles it; the re-seed one). Only the fourth changed, to: the estimate stays at the hand-based position (the resting spot is 5 cm from it, inside the 3 sd gate, and the looks come from a viewpoint the object already used, so fusion adds nothing) and is not the sightings' position. Scenario unchanged. Commit message and the M993 row record "check 2 expectation changed to the Step 3 rule, approved by David, Dec 21". Raw output of the rerun:
```
  PASS  1. the press started a push, and the beaker is unsettled
  PASS  1. the estimate moved 6 cm (x) with the pad
  PASS  1. the estimate's y and z are unchanged by the push
  PASS  1. sd >= 3 cm (the widened sd: 6 cm / reach_sd_n = 3 cm)
  PASS  1. 2 sd reaches back to the old spot
  PASS  1. the source locates an unsettled beaker by depth (its bench-plane use is off)
  PASS  1. the frames are asked for depth while the beaker is unsettled
  PASS  1. after the press ends, the object stays unsettled (no settle without sightings)
  PASS  2. a press does not count as resting
  PASS  2. two sightings in a row are not enough; a far one restarts the run
  PASS  2. the third resting sighting settles it
  PASS  2. the estimate starts from the hand-based position and is updated by fusion, not replaced by the resting sightings
  PASS  3. open fingers, pad on the beaker, no squeeze: not held
  PASS  3. squeezing at open travel (not the width): not held
  PASS  3. fingers closed on nothing: not held
  PASS  3. the fingers stop at the width but the pad is not on the beaker: not held
  PASS  3. still closing: not held yet
  PASS  3. stopped for less than grasp_confirm_s: not held yet
  PASS  3. stopped for grasp_confirm_s with a squeeze: GRASP
  PASS  3. the fusion has the object held
  PASS  3. the grasp offset is the beaker minus the pad at the close
  PASS  3. a grasp of a resting beaker does not mark it unsettled (the closing does not move it)
  PASS  3. the source asks for depth while the beaker is held
  PASS  4. the estimate is the pad plus the offset, every tick, sightings within slip_check_m do not move it
  PASS  4. the held sd is the fixed slip value (5 mm) after 10 cm of travel
  PASS  4. a sighting 10 cm away is a slip: DROP, not a move to the sighting
  PASS  4. after the slip the estimate is the hand's last position, not the sighting
  PASS  4. the slip is a drop: look_needed and unsettled
  PASS  5. drop:pressure at the first tick without squeeze
  PASS  5. not held
  PASS  5. estimate at the hand's last position
  PASS  5. sd widened so 2 sd reaches the floor: sd = height / reach_sd_n
  PASS  5. look_needed and unsettled
  PASS  6. 2 mm closer than the grasp: still held
  PASS  6. 4 mm closer than the grasp: drop:past_width
  PASS  6. look_needed and unsettled after the past-width drop
  PASS  7. release (not a drop)
  PASS  7. not held; position from the hand at the release
  PASS  7. look_needed set, not unsettled, sd = slip value
  PASS  7. after the release the hand's motion does not move it
  PASS  8. the world says held, the fingers open: not held
  PASS  8. the grasp evidence (fingers stopped, squeezing, pad on the beaker) sets held
  PASS  8. the source asks for depth while held
  PASS  8. the held beaker follows the pad read by the source
  PASS  8. src/perception/robot_moves.py imports no simulator (no mujoco)
  PASS  8. the source reads the finger signals through the sensors door
  PASS  9. every key the rules read is in ROBOT_MOVES_CFG
  PASS  9. the held travel range and stall speed are PICK_PLACE_CFG's (read, not copied)
PASS (all checks)
```

## Step 8: checkpoint-2 reruns (seeds 1, 2, 3 in turn, --sighting-log; runs data/runs/ppfix_s*_20261221_195605, logs data/logs/ppfix_*)

## Seed 1  (ppfix_s1_20261221_195605)
Result (summary.json keys): {"chosen_stance": {"pedestal_q": 0.14784358856149854, "task_cfg_q": 0.155, "task_cfg_xy": [0.765, 1.085], "xy": [1.130789111554976, 1.0338103177587032], "yaw": -2.333349140347848}, "episode_end_time_s": 103.30666666677186, "fallback_warning": false, "handoff_time_s": 55.86666666671389, "level": "realistic", "localizer_reads": 173934, "object_source": "perception", "outcome": "SUCCESS", "parking_truth": {"along_cm": -0.494, "cross_cm": -0.888, "distance_cm": 1.016, "heading_deg": 0.212}, "place_offset_mm": 1.79, "result": "success", "result_reason": ""}
End-of-run report head: END-OF-RUN REPORT: result success | episode end 103.31 s (sim time) |  | beaker: status found |   world    (0.8044, 0.6553, 1.1103) m   sd 5.00 mm |   ORACLE   (0.8017, 0.6594, 1.0279) m |   error    4.96 mm horizontal = 0.99 sd | hotplate: status found |   world    (0.8000, 0.6600, 1.0280) m   sd 0.00 mm |   ORACLE   (0.8000, 0.6600, 1.0280) m |   error    0.00 mm horizontal = n/a (sd 0) |  | ORACLE positions are the simulator's truth, for scoring only. The sd is horizontal (1 sd). | 
Event counts: {"grasp": 1, "release": 1}   notes (logged only): {"release_by_target": 1}
Events in time order (first 14): [(69.2, ['grasp']), (83.5, ['release'])]

### Occluder prediction vs render (as the robot made it)

**seed 1**: sightings 338, scored (prediction and render both present) 268, no prediction (depth-located or held) 0, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 268 | 157 | 166 | 29 | 20 | 17.5 % | 12.7 % |
| >= 1 px | arm in front | 136 | 136 | 134 | 0 | 2 | 0.0 % | 1.5 % |
| >= 1 px | no arm in front | 132 | 21 | 32 | 29 | 18 | 90.6 % | 85.7 % |
| >= 10 px | all | 268 | 129 | 166 | 39 | 2 | 23.5 % | 1.6 % |
| >= 10 px | arm in front | 136 | 128 | 134 | 7 | 1 | 5.2 % | 0.8 % |
| >= 10 px | no arm in front | 132 | 1 | 32 | 32 | 1 | 100.0 % | 100.0 % |
| >= 2 % of outline | all | 268 | 110 | 166 | 56 | 0 | 33.7 % | 0.0 % |
| >= 2 % of outline | arm in front | 136 | 110 | 134 | 24 | 0 | 17.9 % | 0.0 % |
| >= 2 % of outline | no arm in front | 132 | 0 | 32 | 32 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 108 | 56 | 52 | 0 |
| top | 32 | 4 | 28 | 0 |
| right | 116 | 83 | 40 | 7 |
| bottom | 148 | 92 | 57 | 1 |

**all seeds**: sightings 338, scored (prediction and render both present) 268, no prediction (depth-located or held) 0, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 268 | 157 | 166 | 29 | 20 | 17.5 % | 12.7 % |
| >= 1 px | arm in front | 136 | 136 | 134 | 0 | 2 | 0.0 % | 1.5 % |
| >= 1 px | no arm in front | 132 | 21 | 32 | 29 | 18 | 90.6 % | 85.7 % |
| >= 10 px | all | 268 | 129 | 166 | 39 | 2 | 23.5 % | 1.6 % |
| >= 10 px | arm in front | 136 | 128 | 134 | 7 | 1 | 5.2 % | 0.8 % |
| >= 10 px | no arm in front | 132 | 1 | 32 | 32 | 1 | 100.0 % | 100.0 % |
| >= 2 % of outline | all | 268 | 110 | 166 | 56 | 0 | 33.7 % | 0.0 % |
| >= 2 % of outline | arm in front | 136 | 110 | 134 | 24 | 0 | 17.9 % | 0.0 % |
| >= 2 % of outline | no arm in front | 132 | 0 | 32 | 32 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 108 | 56 | 52 | 0 |
| top | 32 | 4 | 28 | 0 |
| right | 116 | 83 | 40 | 7 |
| bottom | 148 | 92 | 57 | 1 |

### Coverage (2-D, 2.45 sd)
| set | group | sightings | within 2.45 sd (2-D, full covariance where the fit gave one) | median xy error (mm) |
|---|---|---|---|---|
| seed 1 | all | 338 | 97.9 % | 18.4 |
| seed 1 | before_pick | 169 | 96.4 % | 17.3 |
| seed 1 | after_release | 99 | 99.0 % | 19.2 |
| seed 1 | held (depth) | 70 | 100.0 % | 19.5 |
| seed 1 | fit path | 134 | 94.8 % | 17.6 |
| seed 1 | centre path | 134 | 100.0 % | 18.4 |
| seed 1 | arm in front | 206 | 99.5 % | 18.7 |
| seed 1 | no arm in front | 132 | 95.5 % | 18.4 |
| all seeds | all | 338 | 97.9 % | 18.4 |
| all seeds | before_pick | 169 | 96.4 % | 17.3 |
| all seeds | after_release | 99 | 99.0 % | 19.2 |
| all seeds | held (depth) | 70 | 100.0 % | 19.5 |
| all seeds | fit path | 134 | 94.8 % | 17.6 |
| all seeds | centre path | 134 | 100.0 % | 18.4 |
| all seeds | arm in front | 206 | 99.5 % | 18.7 |
| all seeds | no arm in front | 132 | 95.5 % | 18.4 |

Surface choice: 268 sightings with a choice; rule/surface counts {('old', 'bench'): 1, ('estimate', 'bench'): 2, ('world', 'bench'): 166, ('depth', 'hotplate'): 10, ('estimate', 'hotplate'): 89}; changed against the old rule: 0; put on the hotplate while the beaker truly stood on the bench (z<1.0): new 0, old rule would have 0.
End error (last sighting row of the final object, t=98.4s): room frame dx 2.7 mm, dy -4.2 mm, dz 82.4 mm, |xy| 5.0 mm; relative to the robot (x forward, y left, yaw -133.5 deg): forward 1.2 mm, left 4.8 mm; end sd 5.0 mm.
End error from the perception log's last confirmed row (t=103.2s): xy 5.0 mm, z 82.4 mm, sd 5.0 mm.

### Fused error over time
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 36.0 |  | 28.7 | +0.2 | 32.7 | False |
| 36.0 | first confirmed | 28.7 | +0.2 | 32.7 | False |
| 40.0 |  | 9.9 | +0.2 | 20.8 | False |
| 50.0 |  | 7.2 | +0.2 | 10.1 | False |
| 60.0 |  | 7.2 | +0.2 | 10.1 | False |
| 69.2 | just before pick (grasp) | 7.3 | +0.2 | 10.1 | False |
| 69.4 | PICK | 7.3 | +0.2 | 5.0 | True |
| 70.0 |  | 7.3 | +0.2 | 5.0 | True |
| 80.0 |  | 8.4 | +16.9 | 5.0 | True |
| 83.4 | last held tick | 7.8 | +21.9 | 5.0 | True |
| 83.6 | RELEASE / DROP | 5.0 | +83.2 | 5.0 | False |
| 84.6 | release + 1 s | 5.0 | +82.4 | 5.0 | False |
| 86.6 | release + 3 s | 5.0 | +82.4 | 5.0 | False |
| 90.0 |  | 5.0 | +82.4 | 5.0 | False |
| 100.0 |  | 5.0 | +82.4 | 5.0 | False |
| 103.2 | END | 5.0 | +82.4 | 5.0 | False |

## Seed 2  (ppfix_s2_20261221_195605)
Result (summary.json keys): {"chosen_stance": {"pedestal_q": 0.10183773227235089, "task_cfg_q": 0.155, "task_cfg_xy": [0.765, 1.085], "xy": [0.8900085381233643, 1.1273987674198844], "yaw": -1.8480465627055862}, "episode_end_time_s": 105.26666666677426, "fallback_warning": false, "handoff_time_s": 59.80000000005203, "level": "realistic", "localizer_reads": 176718, "object_source": "perception", "outcome": "SUCCESS", "parking_truth": {"along_cm": -0.587, "cross_cm": -0.413, "distance_cm": 0.718, "heading_deg": -0.059}, "place_offset_mm": 5.3, "result": "success", "result_reason": ""}
End-of-run report head: END-OF-RUN REPORT: result success | episode end 105.27 s (sim time) |  | beaker: status found |   world    (0.8052, 0.6581, 1.1133) m   sd 5.00 mm |   ORACLE   (0.7963, 0.6562, 1.0279) m |   error    9.05 mm horizontal = 1.81 sd | hotplate: status found |   world    (0.8000, 0.6600, 1.0280) m   sd 0.00 mm |   ORACLE   (0.8000, 0.6600, 1.0280) m |   error    0.00 mm horizontal = n/a (sd 0) |  | ORACLE positions are the simulator's truth, for scoring only. The sd is horizontal (1 sd). | 
Event counts: {"grasp": 1, "release": 1}   notes (logged only): {"release_by_target": 1}
Events in time order (first 14): [(69.4, ['grasp']), (82.8, ['release'])]

### Occluder prediction vs render (as the robot made it)

**seed 2**: sightings 311, scored (prediction and render both present) 245, no prediction (depth-located or held) 0, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 245 | 151 | 149 | 19 | 21 | 12.8 % | 13.9 % |
| >= 1 px | arm in front | 124 | 124 | 124 | 0 | 0 | 0.0 % | 0.0 % |
| >= 1 px | no arm in front | 121 | 27 | 25 | 19 | 21 | 76.0 % | 77.8 % |
| >= 10 px | all | 245 | 130 | 149 | 28 | 9 | 18.8 % | 6.9 % |
| >= 10 px | arm in front | 124 | 121 | 124 | 3 | 0 | 2.4 % | 0.0 % |
| >= 10 px | no arm in front | 121 | 9 | 25 | 25 | 9 | 100.0 % | 100.0 % |
| >= 2 % of outline | all | 245 | 112 | 149 | 37 | 0 | 24.8 % | 0.0 % |
| >= 2 % of outline | arm in front | 124 | 112 | 124 | 12 | 0 | 9.7 % | 0.0 % |
| >= 2 % of outline | no arm in front | 121 | 0 | 25 | 25 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 82 | 54 | 28 | 0 |
| top | 47 | 7 | 40 | 0 |
| right | 88 | 113 | 6 | 31 |
| bottom | 133 | 75 | 67 | 9 |

**all seeds**: sightings 311, scored (prediction and render both present) 245, no prediction (depth-located or held) 0, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 245 | 151 | 149 | 19 | 21 | 12.8 % | 13.9 % |
| >= 1 px | arm in front | 124 | 124 | 124 | 0 | 0 | 0.0 % | 0.0 % |
| >= 1 px | no arm in front | 121 | 27 | 25 | 19 | 21 | 76.0 % | 77.8 % |
| >= 10 px | all | 245 | 130 | 149 | 28 | 9 | 18.8 % | 6.9 % |
| >= 10 px | arm in front | 124 | 121 | 124 | 3 | 0 | 2.4 % | 0.0 % |
| >= 10 px | no arm in front | 121 | 9 | 25 | 25 | 9 | 100.0 % | 100.0 % |
| >= 2 % of outline | all | 245 | 112 | 149 | 37 | 0 | 24.8 % | 0.0 % |
| >= 2 % of outline | arm in front | 124 | 112 | 124 | 12 | 0 | 9.7 % | 0.0 % |
| >= 2 % of outline | no arm in front | 121 | 0 | 25 | 25 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 82 | 54 | 28 | 0 |
| top | 47 | 7 | 40 | 0 |
| right | 88 | 113 | 6 | 31 |
| bottom | 133 | 75 | 67 | 9 |

### Coverage (2-D, 2.45 sd)
| set | group | sightings | within 2.45 sd (2-D, full covariance where the fit gave one) | median xy error (mm) |
|---|---|---|---|---|
| seed 2 | all | 311 | 96.5 % | 26.0 |
| seed 2 | before_pick | 133 | 93.2 % | 22.6 |
| seed 2 | after_release | 112 | 98.2 % | 29.9 |
| seed 2 | held (depth) | 66 | 100.0 % | 27.4 |
| seed 2 | fit path | 150 | 92.7 % | 22.7 |
| seed 2 | centre path | 95 | 100.0 % | 29.5 |
| seed 2 | arm in front | 190 | 100.0 % | 27.8 |
| seed 2 | no arm in front | 121 | 90.9 % | 22.4 |
| all seeds | all | 311 | 96.5 % | 26.0 |
| all seeds | before_pick | 133 | 93.2 % | 22.6 |
| all seeds | after_release | 112 | 98.2 % | 29.9 |
| all seeds | held (depth) | 66 | 100.0 % | 27.4 |
| all seeds | fit path | 150 | 92.7 % | 22.7 |
| all seeds | centre path | 95 | 100.0 % | 29.5 |
| all seeds | arm in front | 190 | 100.0 % | 27.8 |
| all seeds | no arm in front | 121 | 90.9 % | 22.4 |

Surface choice: 245 sightings with a choice; rule/surface counts {('old', 'bench'): 1, ('estimate', 'bench'): 2, ('world', 'bench'): 157, ('depth', 'hotplate'): 10, ('world', 'hotplate'): 1, ('estimate', 'hotplate'): 74}; changed against the old rule: 27; put on the hotplate while the beaker truly stood on the bench (z<1.0): new 0, old rule would have 0.
End error (last sighting row of the final object, t=98.2s): room frame dx 8.9 mm, dy 1.9 mm, dz 85.4 mm, |xy| 9.1 mm; relative to the robot (x forward, y left, yaw -105.9 deg): forward -4.3 mm, left 8.0 mm; end sd 5.0 mm.
End error from the perception log's last confirmed row (t=105.2s): xy 9.1 mm, z 85.4 mm, sd 5.0 mm.

### Fused error over time
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 43.4 |  | 15.3 | +0.2 | 23.2 | False |
| 43.4 | first confirmed | 15.3 | +0.2 | 23.2 | False |
| 50.0 |  | 4.3 | +0.2 | 12.7 | False |
| 60.0 |  | 4.3 | +0.2 | 12.7 | False |
| 69.4 | just before pick (grasp) | 4.2 | +0.1 | 12.7 | False |
| 69.6 | PICK | 4.2 | +0.1 | 5.0 | True |
| 70.0 |  | 4.2 | +0.1 | 5.0 | True |
| 80.0 |  | 4.9 | +6.9 | 5.0 | True |
| 82.8 | last held tick | 10.1 | +8.0 | 5.0 | True |
| 83.0 | RELEASE / DROP | 9.1 | +85.5 | 5.0 | False |
| 84.0 | release + 1 s | 9.1 | +85.4 | 5.0 | False |
| 86.0 | release + 3 s | 9.1 | +85.4 | 5.0 | False |
| 90.0 |  | 9.1 | +85.4 | 5.0 | False |
| 100.0 |  | 9.1 | +85.4 | 5.0 | False |
| 105.2 | END | 9.1 | +85.4 | 5.0 | False |

## Seed 3  (ppfix_s3_20261221_195605)
Result (summary.json keys): {"chosen_stance": {"pedestal_q": 0.21926350841326242, "task_cfg_q": 0.155, "task_cfg_xy": [0.765, 1.085], "xy": [1.130040635740993, 1.001911965794957], "yaw": -2.781919972528672}, "episode_end_time_s": 114.19333333345183, "fallback_warning": false, "handoff_time_s": 70.92000000006561, "level": "realistic", "localizer_reads": 192968, "object_source": "perception", "outcome": "SUCCESS", "parking_truth": {"along_cm": -1.898, "cross_cm": 0.609, "distance_cm": 1.993, "heading_deg": -0.277}, "place_offset_mm": 7.66, "result": "success", "result_reason": ""}
End-of-run report head: END-OF-RUN REPORT: result success | episode end 114.19 s (sim time) |  | beaker: status found |   world    (0.7823, 0.6562, 1.1086) m   sd 5.00 mm |   ORACLE   (0.7940, 0.6552, 1.0279) m |   error    11.77 mm horizontal = 2.35 sd | hotplate: status found |   world    (0.8000, 0.6600, 1.0280) m   sd 0.00 mm |   ORACLE   (0.8000, 0.6600, 1.0280) m |   error    0.00 mm horizontal = n/a (sd 0) |  | ORACLE positions are the simulator's truth, for scoring only. The sd is horizontal (1 sd). | 
Event counts: {"grasp": 62, "drop:slip": 61, "release": 1}   notes (logged only): {"release_by_target": 1}
Events in time order (first 14): [(85.7, ['grasp']), (86.0, ['drop:slip']), (86.1, ['grasp']), (86.2, ['drop:slip']), (86.3, ['grasp']), (86.4, ['drop:slip']), (86.5, ['grasp']), (86.6, ['drop:slip']), (86.7, ['grasp']), (86.8, ['drop:slip']), (86.9, ['grasp']), (87.0, ['drop:slip']), (87.1, ['grasp']), (87.2, ['drop:slip'])]

### Occluder prediction vs render (as the robot made it)

**seed 3**: sightings 324, scored (prediction and render both present) 189, no prediction (depth-located or held) 74, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 189 | 128 | 125 | 6 | 9 | 4.8 % | 7.0 % |
| >= 1 px | arm in front | 120 | 120 | 117 | 0 | 3 | 0.0 % | 2.5 % |
| >= 1 px | no arm in front | 69 | 8 | 8 | 6 | 6 | 75.0 % | 75.0 % |
| >= 10 px | all | 189 | 118 | 125 | 10 | 3 | 8.0 % | 2.5 % |
| >= 10 px | arm in front | 120 | 118 | 117 | 2 | 3 | 1.7 % | 2.5 % |
| >= 10 px | no arm in front | 69 | 0 | 8 | 8 | 0 | 100.0 % | n/a |
| >= 2 % of outline | all | 189 | 114 | 125 | 13 | 2 | 10.4 % | 1.8 % |
| >= 2 % of outline | arm in front | 120 | 114 | 117 | 5 | 2 | 4.3 % | 1.8 % |
| >= 2 % of outline | no arm in front | 69 | 0 | 8 | 8 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 92 | 58 | 35 | 1 |
| top | 69 | 51 | 21 | 3 |
| right | 89 | 96 | 12 | 19 |
| bottom | 111 | 77 | 38 | 4 |

**all seeds**: sightings 324, scored (prediction and render both present) 189, no prediction (depth-located or held) 74, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 189 | 128 | 125 | 6 | 9 | 4.8 % | 7.0 % |
| >= 1 px | arm in front | 120 | 120 | 117 | 0 | 3 | 0.0 % | 2.5 % |
| >= 1 px | no arm in front | 69 | 8 | 8 | 6 | 6 | 75.0 % | 75.0 % |
| >= 10 px | all | 189 | 118 | 125 | 10 | 3 | 8.0 % | 2.5 % |
| >= 10 px | arm in front | 120 | 118 | 117 | 2 | 3 | 1.7 % | 2.5 % |
| >= 10 px | no arm in front | 69 | 0 | 8 | 8 | 0 | 100.0 % | n/a |
| >= 2 % of outline | all | 189 | 114 | 125 | 13 | 2 | 10.4 % | 1.8 % |
| >= 2 % of outline | arm in front | 120 | 114 | 117 | 5 | 2 | 4.3 % | 1.8 % |
| >= 2 % of outline | no arm in front | 69 | 0 | 8 | 8 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 92 | 58 | 35 | 1 |
| top | 69 | 51 | 21 | 3 |
| right | 89 | 96 | 12 | 19 |
| bottom | 111 | 77 | 38 | 4 |

### Coverage (2-D, 2.45 sd)
| set | group | sightings | within 2.45 sd (2-D, full covariance where the fit gave one) | median xy error (mm) |
|---|---|---|---|---|
| seed 3 | all | 324 | 91.4 % | 22.6 |
| seed 3 | before_pick | 182 | 98.9 % | 16.9 |
| seed 3 | after_release | 81 | 77.8 % | 26.9 |
| seed 3 | held (depth) | 61 | 86.9 % | 36.8 |
| seed 3 | fit path | 80 | 97.5 % | 15.6 |
| seed 3 | centre path | 109 | 100.0 % | 18.4 |
| seed 3 | arm in front | 230 | 90.9 % | 25.3 |
| seed 3 | no arm in front | 94 | 92.6 % | 18.7 |
| all seeds | all | 324 | 91.4 % | 22.6 |
| all seeds | before_pick | 182 | 98.9 % | 16.9 |
| all seeds | after_release | 81 | 77.8 % | 26.9 |
| all seeds | held (depth) | 61 | 86.9 % | 36.8 |
| all seeds | fit path | 80 | 97.5 % | 15.6 |
| all seeds | centre path | 109 | 100.0 % | 18.4 |
| all seeds | arm in front | 230 | 90.9 % | 25.3 |
| all seeds | no arm in front | 94 | 92.6 % | 18.7 |

Surface choice: 189 sightings with a choice; rule/surface counts {('old', 'bench'): 1, ('estimate', 'bench'): 2, ('world', 'bench'): 179, ('estimate', 'hotplate'): 7}; changed against the old rule: 0; put on the hotplate while the beaker truly stood on the bench (z<1.0): new 0, old rule would have 0.
End error (last sighting row of the final object, t=98.0s): room frame dx -17.9 mm, dy -1.2 mm, dz 67.3 mm, |xy| 17.9 mm; relative to the robot (x forward, y left, yaw -159.6 deg): forward 17.2 mm, left -5.1 mm; end sd 5.0 mm.
End error from the perception log's last confirmed row (t=114.0s): xy 11.8 mm, z 80.7 mm, sd 5.0 mm.

### Fused error over time
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 49.8 |  | 15.5 | +0.2 | 40.4 | False |
| 49.8 | first confirmed | 15.5 | +0.2 | 40.4 | False |
| 50.0 |  | 15.5 | +0.2 | 40.4 | False |
| 60.0 |  | 5.0 | +0.2 | 14.2 | False |
| 70.0 |  | 5.0 | +0.2 | 14.2 | False |
| 80.0 |  | 5.0 | +0.2 | 14.2 | False |
| 85.6 | just before pick (grasp) | 4.8 | -0.1 | 14.2 | False |
| 85.8 | PICK | 4.6 | +0.1 | 5.0 | True |
| 85.8 | last held tick | 4.6 | +0.1 | 5.0 | True |
| 86.0 | RELEASE / DROP | 15.9 | +55.0 | 507.4 | False |
| 87.0 | release + 1 s | 15.6 | +55.1 | 507.5 | False |
| 89.0 | release + 3 s | 15.4 | +54.7 | 522.7 | False |
| 90.0 |  | 14.7 | +55.4 | 536.9 | False |
| 100.0 |  | 11.8 | +80.7 | 5.0 | False |
| 110.0 |  | 11.8 | +80.7 | 5.0 | False |
| 114.0 | END | 11.8 | +80.7 | 5.0 | False |


### Counts of events per seed
| seed | grasp | release | drop (all) | push | slip drops |
|---|---|---|---|---|---|
| 1 | 1 | 1 | 0 | 0 | 0 |
| 2 | 1 | 1 | 0 | 0 | 0 |
| 3 | 62 | 1 | 61 | 0 | 61 |
Before (diagnostic): seed 1: 1 grasp, 1 drop:pressure at 83.5 s; seed 3: 60 drop:slip.

### Occluder prediction vs render, pooled over the three seeds (as the robot made it)
| render truth | looks scored | render occluded | predicted | false alarms | misses |
|---|---|---|---|---|---|
| >= 1 px | 702 | 436 | 440 | 54 | 50 |
| (diagnostic before: 686 scored) | 686 | 423 | 669 | 246 | 0 |
Pooled >= 1 px: false alarms fell from 246 to 54, but misses rose from 0 to 50 (seed 1: 20, seed 2: 21, seed 3: 9; mostly looks with no arm in front, 18+21+6 of them). The misses are looks where the render shows an occluder the robot does not predict. Not diagnosed.

### Seed 2
It succeeded. In the diagnostic it failed at the pick (STALL BACK, 115 mm). I did not diagnose why: the occluder prediction and fits changed, which changes the estimate the pick uses. This is not proof that the fixes cured the stall; one seed each.

## What I noticed, did not change
- The release sets the position to the hand's position (robot_moves.py release branch, fusion.set_position(name, pad)) not pad + the grasp offset. After the release the estimate's z is 83 / 85 / 81 mm too high in the three seeds (pad height vs beaker base). Horizontal error is small (5.0, 9.1, 11.8 mm) with sd 5.0 mm (1.0, 1.8, 2.4 sd horizontally by the end-of-run report: 0.99 sd and 1.81 sd for seeds 1, 2).
- Seed 3 grasp/slip loop at the pick (61 drop:slip, 85.7 s onwards; the diagnostic run had 60 slip drops too, so the loop is not new; its cause here is not known), with the post-drop sd widened to 507 mm in between. New slip source not diagnosed; held-depth sightings now come from clear pixels only (M993) and the slip check compares them with the hand-predicted place.
- In seed 3 the held (depth) coverage fell to 86.9 % and after_release to 77.8 % (2-D 2.45 sd), against 100 % and 99 % in the diagnostic: the sd values after the drop loop do not cover the errors.

## Could not determine
- The image-check count of the 77 looks (harness has no depth, see Step 5).
- Whether the miss increase (0 to 50) comes from removing the housing box, from the new clear-pixel logic, or from different runs.
- Why seed 2 now succeeds.
- The cause of seed 3's slip loop.
- The localizer's own shift while stopped: its per-tick log was not saved; the proxy was the camera pose error.

## Opus review (fresh read-only subagent, model opus; flags as returned, not fixed)
High: (1) post-placement accuracy claim not supported: estimate unchanged after release in all seeds; place looks added no evidence (97 of 98, 110 of 111, 79 of 80 did not); 3-D error 82 mm at sd 5 mm. (2) seed 2: all 27 looks that changed surface were after the release with the beaker truly on the plate, put on the bench by the stale world-model supported_by. (3) a second beaker object (beaker_1) was created after release in every seed (98.55 s, 83.35 s, 98.15 s); in seed 2 it is on the bench at z 0.96. (4) "did not stop the estimate" was unsupported.
Medium: (5) clear-pixel depth also applies to held depth (source.py:517), an extension; coverage of held depth fell to 86.9 % in seed 3. (6) bench validity rule changed (source.py:627). (7) the claim that the image-check harness would give the same 77 was asserted, not run. (8) margin 1 mm not set by the wobble method. (9) new check 2 locks in the open-point behaviour (estimate stays at the hand position). (10) report contradictions on seed 3's loop (fixed in this version). (11) test results given as exit codes, raw output only for robot_moves. (12) the byte-identical baseline file's provenance (it is the bench output saved from main earlier; project baselines under experiments/baselines and data/cc_baseline were not checked).
Low: (13) report structure (fixed here: plain summary and Needs a decision at the top; the technical block is in the chat message); (14) floor-surface sightings labelled box_centre_bench; (15) mark_moved_by_surface marks the first beaker object by name even if held; (16) no test for the depth rule or the MOVED-by-no-surface path; (17) aa_check.py is in ~/scratch, not in the repo; (18) Step 4 rests on a proxy; (19) floor_z_m not labelled PROVISIONAL (a map fact).
Checked and found consistent by the review: Step 1 (one shape), the Step 2 table, the reseed rule, depth_min_clear_px labelled PROVISIONAL, the not-built flags, no other config numbers changed, no other existing test changed.
