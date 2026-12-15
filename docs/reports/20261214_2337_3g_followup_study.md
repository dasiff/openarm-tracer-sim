# Item 3g follow-up: NAV-76, the camera refusals, start 25, and the threshold sweep (Dec 14)

Branch p3g2-study (worktree ot-p3g2a), made from main 8d47aaf. Not merged, not pushed. Every value is PROVISIONAL.
Decisions: NAV-70 (stays on), NAV-76 (unseen space counts as NOT clear), NAV-77 (checked volume), NAV-78 (seen-as-empty test), NAV-79 (study options).

## Summary

| Item | Result |
|---|---|
| 1. NAV-76 implemented | Config `unseen_counts_as_blocked` True (src/robot_specs.py DEPTH_CHECK_SPECS). No camera: no change. |
| 2. 30 starts, camera on, NAV-76 on | **0 of 30 confident**, 0 false confidences. All 30 stop with "no clear space to turn: upper body in the strip". The check cannot pass as built (see section 1). |
| 3. Control, no camera (30 starts) | 26 of 30 confident, 0 false, worst error at confidence 3.18 cm, median 9.6 s. |
| 4. The 10 false refusals (under 1 cm) | Cause: the believed HEADING is 0.3 to 0.7 deg off (the filter's ordinary heading error), and the 5 cm tolerance at fixture edges fails at 0.90 share. Not a render, pan or pose-timing bug. Thresholds not changed. |
| 5. Start 25 | Yes, decision 2 changes it. Original 3g run (NAV-76 off): the retry drive was stopped by a real obstacle, the static wall "wall_s" 0.87 m ahead, inside the drive's margin (32.7 s). NAV-76 on: stopped at t = 0 before any move ("no clear space to turn"); the retry drive is not reached. Neither run is confident. |
| 6. Threshold sweep, NAV-76 on (as asked) | 0 of 30 at all seven settings, because NAV-76 stops every start before any confirmation. The sweep shows nothing. |
| 6b. Threshold sweep, NAV-76 off (supplementary) | Not run: dropped on the manager's instruction (section 6b). |

Found on the way (not fixed, for David): a band-height bug in the NAV-70 code (section 3).

## 1. What "unseen" means geometrically (NAV-76)

Read first: `DepthChecker.circle_blocked` and `forward_blocked` (src/depth_check.py, before this change) counted only band points: depth points at least 0.25 m above the floor (upper_band_low_m), in the circle (or the strip / corridor), seen from the sweep pans (-90, 0, 90) at level tilt. A point that the camera did not see at all made no difference: the move was clear.

With NAV-76 the checked volume is sampled on a grid (0.05 m in x and y, 0.10 m in height, NAV-77) from the band's floor up to the camera's height. A checked point is "seen" if some pan of the check puts it inside the image, not on the robot's own body, with no surface nearer than the point (less 0.05 m, NAV-78). Any unseen point makes the move not clear. The robot's own sweep (radius below the home sweep radius, 0.414 m) and footprint are not checked.

Geometry (experiments/nav76_geometry.py, empty views, no depth; data/logs/nav76_geometry/20261214_2233/nav76_geometry.json):

- Camera height above the floor: 1.466 m (level tilt), 1.442 m at 50 deg below level.
- Vertical field: -33.8 to +33.8 deg about level (the build), so the field at 50 deg below level is 16.2 to 83.8 deg below level. Horizontal field: +-50 deg about each pan.
- At level tilt, a point at radius r and height h is in the vertical field only if (1.466 - h) / r <= tan(33.8 deg) = 0.67. At r = 0.46 m (the clear circle) that needs h >= 1.16 m. So the near field of the clear circle below about 1.2 m is never seen at level tilt.
- The pans -90, 0, 90 cover azimuths -140 to +140 deg. The sector behind the robot (about 140 to 220 deg) is never seen at any tilt. (NAV-76 wrote "about 40 degrees"; the measured sector is about 80 degrees.)

Measured share of the checked points inside a view (no scene):

| Check | Points | Seen, level tilt (build) | Seen, 50 deg below level |
|---|---|---|---|
| Clear circle, sweep pans -90/0/90 | 798 | 12 % | 82 % |
| Clear circle, by azimuth at 50 deg | | 0 % behind (150 to 180 deg), 11 to 20 % in front at level | 27 % (150 to 180), 93 % in front |
| Creep strip, pan 0 | 896 | 18 % | 93 % |
| Retry corridor, pan 0 | 3080 | 24 % | 82 % |

Consequence: at level tilt the circle is 88 % unseen, so NAV-76 blocks the first turn. At 50 deg tilt the behind sector (always unseen) still blocks it. As decided, NAV-76 cannot pass with any neck tilt: see Needs a decision A.

## 2. The 30 starts with the camera and NAV-76 on

Run: data/logs/p3g2a/study_20261214_2233_nav76 (self_orientation_check.json, log study_20261214_2233_nav76.log). 177 s.

- Confident: 0 of 30. False confidences: 0.
- Stops: all 30 "no clear space to turn: upper body in the strip". Refusals: 56 circle refusals with unseen points, 30 creep-strip refusals with unseen points, 2 circle refusals on a band point.
- The first refusal is at t = 0 in most starts: the clear circle is unseen before the robot moves.

## 3. The control without the camera (30 starts)

Run: data/logs/p3g2a/study_20261214_2253_nocam (1096 s).

| | Camera, 28/30 build (ot-p3g v2) | Camera, NAV-76 on (this study) | No camera (control) |
|---|---|---|---|
| Confident | 28 of 30 | 0 of 30 | 26 of 30 |
| False confidences | 0 | 0 | 0 |
| Worst error at confidence | 3.07 cm | none | 3.18 cm |
| Median time to confidence | 11.35 s | none | 9.6 s |
| Camera refusals | 13 in 8 starts (10 under 1 cm true error) | 0 (stopped earlier) | 0 |
| Upper-body refusals | 17 (16 circle, 1 corridor) | 88 (56 circle unseen, 30 creep strip unseen, 2 band) | 0 |
| Stop reasons | could not find position (14); retry drive blocked, wall (25) | no clear space, upper body (30) | "full turn failed: N7 forbids the retry drive" (5, 14, 21, 25) |

Confound: with a camera the retry drive is allowed (allow_checked_moves_while_lost). Without one the N7 rule stops the start after a failed full turn. Starts 5 and 21 differ for that reason, not for the confirmation. A no-camera run with --allow-forward would separate the two; not run.

## 4. The 10 false refusals under 1 cm (diagnosis)

The table lists the 10 under 1 cm, the 3 over 1 cm, and 2 passing controls.

Script: experiments/camera_refusal_diagnosis.py (read-only; oracle true pose). Run on the 28/30 build's checks (--before-nav76), starts 1, 10, 13, 16, 17, 25, 27, 29 (refusals) and 0, 8 (passing controls). Output data/logs/camera_refusal_diag/20261214_2202/diagnosis.json. The shares reproduce the 28/30 run exactly (for example start 1 at 9.6 s: 0.6529).

For each confirmation the script records: aimed pan, state, turn rate (15 deg/s in every refusal), the believed and true poses, four expected images (believed pose; true pose; true position with believed heading; believed position with true heading), the renderer's camera pose against the true camera pose, the disagreement map, the age of the last filter update and of the scan (0.0 s for the scan in every case).

Results (selected; full table in the JSON):

| Start, time | Verdict | Share as used | Share at true pose | Share, true xy + believed heading | Share, believed xy + true heading | Position error | Heading error | Disagreeing samples: nearer / farther; share on an expected edge |
|---|---|---|---|---|---|---|---|---|
| 1, 9.6 s | refused | 0.653 | 0.980 | 0.614 | 0.980 | 0.52 cm | -0.40 deg | 935 / 123; 57 % |
| 1, 10.6 s | refused | 0.821 | 0.983 | 0.834 | 0.983 | 0.41 cm | +0.32 deg | 123 / 843; 100 % |
| 1, 12.5 s | refused | 0.579 | 0.984 | 0.615 | 0.984 | 0.33 cm | +0.55 deg | 387 / 1829; 65 % |
| 1, 13.7 s | refused | 0.768 | 0.990 | 0.780 | 0.990 | 0.16 cm | +0.52 deg | 197 / 1417; 78 % |
| 13, 8.4 s | refused | 0.805 | 0.987 | 0.803 | 0.977 | 0.24 cm | +0.56 deg | 315 / 408; 77 % |
| 16, 8.2 s | refused | 0.888 | 0.998 | 0.897 | 0.998 | 0.49 cm | +0.67 deg | 207 / 303; 66 % |
| 17, 14.6 s | refused | 0.889 | 0.995 | 0.914 | 0.995 | 0.53 cm | +0.73 deg | 797 / 119; 33 % |
| 27, 9.6 s | refused | 0.562 | 0.991 | 0.555 | 0.991 | 0.57 cm | +0.63 deg | 154 / 1482; 54 % |
| 27, 19.0 s | refused | 0.722 | 0.997 | 0.666 | 0.997 | 0.88 cm | -0.73 deg | 1230 / 245; 30 % |
| 29, 21.9 s | refused | 0.771 | 0.982 | 0.760 | 0.982 | 0.39 cm | -0.40 deg | 242 / 747; 100 % |
| 10, 12.2 s (over 1 cm) | refused | 0.810 | 0.996 | 0.897 | 0.994 | 3.19 cm | +0.39 deg | 610 / 115; 67 % |
| 29, 26.4 s (over 1 cm) | refused | 0.482 | 0.987 | 0.539 | 0.957 | 1.72 cm | -0.68 deg | 742 / 1842; 43 % |
| 25, 31.8 s, face (over 1 cm) | refused | 0.782 | 0.999 | 0.991 | 0.790 | 9.82 cm | +0.18 deg | 2141 / 97; 11 % |
| 0, 7.8 s (control, pass) | pass | 0.976 | 0.993 | 0.986 | 0.978 | 1.35 cm | +0.11 deg | 46 / 124; 89 % |
| 8, 9.2 s (control, pass) | pass | 1.000 | 1.000 | 1.000 | 1.000 | 0.61 cm | +0.08 deg | 0 / 0 |

Findings:

1. The renderer and the expected image agree on the camera pose: the render's camera equals the true camera pose (0.00 mm, 0.000 deg) at the aimed pan in every confirmation. No pan mismatch and no stale pose in the render path.
2. At the true pose every refusal under 1 cm agrees at 0.98 to 1.00, far above 0.90. The map is right.
3. Moving only the believed position (keeping the true heading) leaves the share at the true value (0.98). Moving only the believed heading (keeping the true position) drops it to 0.54 to 0.83. The position error (under 1 cm) does not matter; the heading error does.
4. Heading error against share, all 27 confirmations in these 10 starts (data from the JSON):

| abs heading error | Confirmations | Share (true xy, believed heading), min / median / max | Passes |
|---|---|---|---|
| 0.00 to 0.15 deg | 4 | 0.986 / 1.000 / 1.000 | 4 |
| 0.15 to 0.30 deg | 2 | 0.986 / 0.991 / 0.991 | 1 |
| 0.30 to 0.50 deg | 7 | 0.614 / 0.834 / 0.963 | 3 |
| 0.50 to 0.80 deg | 9 | 0.539 / 0.780 / 0.937 | 1 |

5. The disagreeing samples sit on depth edges of the fixtures (30 to 100 % of them on an expected edge, median about 65 % in the 13 refusals). Their sign is mixed: among the 10 refusals under 1 cm, measured nearer than the map in 3 (start 1 at 9.6 s, start 17, start 27 at 19.0 s) and farther in 7. A 0.4 to 0.7 deg heading error at 3 to 8 m moves an edge by about 2 to 7 cm, which can exceed the 5 cm tolerance at a 0.90 share. Not a single offset, so no fixed correction is implied.
6. Turning: all 10 refusals fall in a turn (state turn or face). The lidar confirmation runs during turns, so the check is made while turning. The data show no clear turn-only link: the heading error at refusals (0.3 to 0.7 deg) is also present in passes (for example start 17 at 15.6 s: 0.40 deg passes at 0.963).

Cause: the believed heading carries the filter's ordinary heading error (0.1 to 0.7 deg here). The confirmation's tolerance (confirm_tol_m 0.05 m) and share (0.90) reject that error at edges. NAV-73's calibration used 3 deg heading errors (caught in all 12), so sub-degree errors were never tested. This is a threshold-versus-error issue, not a bug. No threshold was changed. See Needs a decision C.

## 5. Start 25: what blocked the retry drive

Run: diagnosis of start 25 (data/logs/camera_refusal_diag/20261214_2233_s25 and 20261214_2253_s25geom), 28/30 checks.

- The stop: "retry drive blocked: upper body in the corridor", at 32.68 s, state face (the robot had turned to the open direction).
- Blocking points: 1350 depth points in the corridor (x 0 to 0.958 m ahead, |y| <= 0.41 m), at pan 0.
- Where: 0.87 to 0.96 m ahead of the base origin, 0.26 to 0.40 m to the right (left y -0.40 to -0.26), image columns 102 to 116 (right of centre), all image rows.
- Height: 1.01 to 2.24 m above the floor. The level camera at 1.47 m sees only the upper part of this surface at 0.9 m; the lower part is outside its field.
- Object: the static scene geom "wall_s" (world body), which the ray from the camera hits for all sampled points (mj_ray, robot geoms skipped; the first run named only the camera housing, which is why the second describer exists).
- Real obstacle: yes. The corridor's end (0.958 m) is the drive's 0.5 m plus the margin 0.10 m plus the footprint half length 0.358 m. The wall's nearest point is at 0.869 m, so after the 0.5 m drive the front would be about 1 cm from the wall on the right side. A real block, not a false one.
- Comparison (the question of decision 2): the original 3g run (ot-p3g study v2, NAV-76 off; /home/vboxuser/projects/ot-p3g/data/logs/p3g/study_20261214_v2/self_orientation_check.json, row 25) against this study's NAV-76-on run (data/logs/p3g2a/study_20261214_2233_nav76, row 25). Same start, same seeds, harsh level.

| | Original 3g run (NAV-76 off) | NAV-76 on |
|---|---|---|
| Status | stopped: "retry drive blocked: upper body in the corridor" | stopped: "no clear space to turn: upper body in the strip" |
| Time of stop | 32.7 s, after one full turn (true turn 490 deg) | 0.0 s, before any move |
| Camera refusals | 1 (face, 31.8 s, share 0.78, true error 9.82 cm: a correct refusal) | none (no confirmation reached) |
| Upper-body checks | retry corridor blocked (1350 points, the wall_s) | clear circle 700 of 798 points unseen; creep strip 732 of 896 unseen |
| Confident | no | no |

So decision 2 changes the outcome: the start now stops at the first check, and the retry-drive question (a real wall, section 5 above) is never reached. The NAV-76 stop is a visibility stop, not an obstacle: the lidar's creep check is clear (nearest return 0.60 m).

## 6. Threshold sweep

### 6a. As asked: NAV-76 on (7 runs, 30 starts each)

Defaults (DEPTH_CHECK_SPECS, read-only): confirm_tol_m 0.05 m, confirm_occlusion_m 0.10 m, confirm_share 0.90, confirm_min_samples 300, aim_jump_m 0.10 m, stride_px 4, max_depth_m 12.0, upper_band_low_m 0.25 m.

| Setting (one changed) | Confident /30 | False confidences | Camera refusals | Under 1 cm | Stops |
|---|---|---|---|---|---|
| default (baseline, NAV-76 on) | 0 | 0 | 0 | 0 | 30 "no clear space, upper body" |
| confirm_share 0.80 | 0 | 0 | 0 | 0 | 30 same |
| confirm_share 0.85 | 0 | 0 | 0 | 0 | 30 same |
| confirm_share 0.95 | 0 | 0 | 0 | 0 | 30 same |
| confirm_tol_m 0.03 | 0 | 0 | 0 | 0 | 30 same |
| confirm_tol_m 0.08 | 0 | 0 | 0 | 0 | 30 same |
| confirm_occlusion_m 0.05 | 0 | 0 | 0 | 0 | 30 same |
| confirm_occlusion_m 0.20 | 0 | 0 | 0 | 0 | 30 same |

Reason: no start reaches a camera confirmation with NAV-76 on, so no confirm threshold can act. The sweep is a null result by construction. Folders data/logs/p3g2a/sweep_<name>_20261214_2253.

### 6b. Supplementary: NAV-76 off (the build the thresholds act on)

Not run. The NAV-76-off sweep (seven runs, about 2.2 h) was queued and then dropped on the manager's instruction (Dec 14, late evening): it was not asked for and it blocked the shared memory queue. Its job was removed before it started (tmux session p3g2a_chain4 killed; no output folders were written). The NAV-76-off reference the question needs is the original 3g run (section 5 table; the 28 of 30 study v2). The thresholds therefore have NO measured effect on the 30 starts in this study. Each threshold line above is with NAV-76 on, where no start reaches a confirmation.

## 7. Tests

Run through `experiments/run_capped.sh` (CAP_GB=4, 150 s spacing), queue script data/logs/p3g2a/tests_20261214_2323.sh, summary data/logs/p3g2a/tests_20261214_2323.summary.

| Test | Exit | Checks | Log |
|---|---|---|---|
| experiments/self_orientation_test.py | 0 | 22 of 22 pass | data/logs/p3g2a/test_self_orientation_test_20261214_2323.log |
| experiments/nav_n7_forward_gate_test.py | 0 | 17 of 17 pass | data/logs/p3g2a/test_nav_n7_forward_gate_test_20261214_2323.log |
| experiments/localizer_test.py | 0 | 10 of 10 pass | data/logs/p3g2a/test_localizer_test_20261214_2323.log |
| experiments/four_doors_guard_test.py | 0 | guard passes (labels and reads as re-pinned) | data/logs/p3g2a/test_four_doors_guard_test_20261214_2323.log |

Re-pin: four_doors_guard_test.py had its `src/self_orientation.py` read keys moved by +2 lines (the NAV-76 edits); labels and expected values unchanged. Before the re-pin the guard failed on 23 unlisted reads and label mismatches. No expected value was changed.

## 8. Band-height bug (NAV-70 code; not fixed)

Where: `src/depth_check.py` line 129, `upper_points`: `return pts, pts[:, 2] + float(base_z)`. The points are computed from `camera_pose` (lines 53 to 60), which returns WORLD coordinates (the base origin is placed at z = base_z, qpos line 60), so the points' z is already the world height; adding base_z (0.1527 m) counts the base height twice. The band (`upper_band_low_m` 0.25 m) is then reached at 0.25 - 0.153 = 0.10 m above the floor. The docstring says "in the BASE frame", so the code and its docstring disagree. Measured: the camera sits at 1.466 m above the floor (nav76_geometry). NAV-76's checked volume (`checked_grid`, line 244) uses the same frame, so it starts at 0.10 m too.

Effect on main: YES. Main has since wired the camera into the live localizer, ON by default (main commits 3a63572 and ca2253d, NAV-75 and NAV-80: `LOCALIZER_SPECS["camera_position_check"]` True, `src/localizer_setup.py` builds the camera). So on main, the live lost-state upper-body checks (the circle, the creep strip, the retry corridor) and the camera confirmation use the band that starts at 0.10 m. The 28 of 30 v2 build (the study numbers in this report) has the same bug. Objects 0.10 to 0.25 m high count as upper-body points on main. The fix (base-frame camera pose, so the heights are z + base_z as the docstring says) changes main's results and needs a decision and a re-run. Not applied here.

Note on the base: this branch (p3g2-study) is made from 8d47aaf. Main has 61 newer commits, including the camera wiring. The statements in this report and in the README and design plan that the camera is "not wired into the live pipeline (NAV-75)" describe this branch only; they are stale for main. Merging this branch needs a rebase onto main first (not done; not merged).

## Needs a decision

A. NAV-76 as decided cannot pass. The clear circle always has unseen points behind the robot (the sector the pans cannot reach) and below the level camera's view. Options:
  1. Keep NAV-76 as decided: the upper-body checks never pass; the lost robot cannot turn (the study shows 0 of 30).
  2. Count the sector behind the neck as seen when the base turns: the checks accumulate what the camera sees during the turn, so the robot checks each direction as it turns (a design change; needs the turn rule).
  3. Accept the sector behind the neck as not checked (the lidar still checks it), and keep NAV-76 for the rest of the circle.
  4. Tilt the neck to about 50 deg below level during the checks (near-field view 82 % of the circle; the behind sector still needs option 2 or 3). A neck-motion decision (physical layout, the neck's speed).
  Recommendation for discussion: option 3 or 2; option 4 alone does not pass.

B. Band-height bug (section 8): fix the camera frame (base frame) as described. Changes the NAV-70 results; re-run needed. Not applied.

C. False refusals from heading error (section 4): the confirmation's 5 cm tolerance and 0.90 share reject the filter's 0.3 to 0.7 deg heading error at fixture edges. Options:
  1. Widen confirm_tol_m (0.08 m; the sweep shows the effect if run with NAV-76 off, section 6b).
  2. Lower confirm_share (0.80; section 6b).
  3. Estimate a heading offset first (search +-1 deg for the best agreement, then compare), so the test checks position and map consistency, not the filter's heading.
  4. Recalibrate on poses with realistic filter errors (0.3 to 0.8 deg), not only 3 deg (NAV-73).
  Not changed here.

D. Retry-drive confound: a camera run allows the retry drive, a no-camera run does not. A no-camera run with --allow-forward would show the confirmation's own effect (not run).

E. Start 25: a real wall; no decision needed unless the retry-drive margin (0.10 m) is to change.

## Files

- Code: src/depth_check.py (NAV-76 checked volume, seen test, unseen count), src/self_orientation.py (sweep and footprint excluded; logs of the reason), src/robot_specs.py (NAV-70 comment, NAV-76 to NAV-78 values).
- Experiments: experiments/camera_refusal_diagnosis.py (read-only diagnosis; --before-nav76), experiments/nav76_geometry.py (visibility geometry), experiments/study_table.py (side-by-side table from study JSON), experiments/self_orientation_check.py (--depth-spec KEY=VALUE, NAV-79), experiments/four_doors_guard_test.py (self_orientation keys re-pinned by +2 lines, same labels).
- Runs: data/logs/p3g2a/ (study_20261214_2233_nav76, study_20261214_2253_nocam, sweep_*_20261214_2253, chain logs), data/logs/camera_refusal_diag/ (20261214_2202, 20261214_2233_s25, 20261214_2253_s25geom), data/logs/nav76_geometry/20261214_2233.
- Docs: docs/mpvi_decisions.md (NAV-70 and NAV-76 DECIDED, NAV-77 to NAV-79 new), docs/progress.md, README (item 3g paragraph), docs/design_plan.md (section 13, item 3g).
