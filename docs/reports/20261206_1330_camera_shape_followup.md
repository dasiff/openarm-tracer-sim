# Camera shape follow-up: 4:3 image, mounts and the +30 cm case (calculation only)

Date: 2026-12-06, 13:30. Addendum to `docs/reports/20261204_1853_camera_pedestal_study.md` (commit b0ceb3a). Brief: the 5eea follow-up of 2026-12-06 (camera shape, why the wide cells fail, the +30 cm mount).
Scope: calculation only. No physics, no episodes, no renders. The same grid, study world and checks as b0ceb3a. Nothing in `src/`, config or tests was changed. Scripts and raw tables are in `~/runs/camera_study/` (outside the repo): `followup.py`, `model_check_fix.py`, `analyze_followup.py`, `followup_figs.py`, `mount30_geometry.py`.

## Summary

- **A taller 4:3 picture (same horizontal field, 640x480) lets more stances through.** At the current mount, 12,702 stances pass against 10,219 with the 16:9 camera. With the mount 10 cm up and 20 cm back, 18,298 pass against 16,973.
- **A narrower 4:3 picture (same vertical field, 55 degrees) lets fewer through.** It passes 5,523 at the current mount and 16,012 with the mount moved.
- **The beaker is never too small in any of these.** The smallest beaker width among passing stances is 26.3 px, and the flag is 20 px. No setting in the tables goes below 20 px.
- **The same 14 cells (28 layouts) fail before the camera is involved.** No stance in them reaches the view check, so no camera change can fix them. In 25 of the 28 layouts the last stances are removed by the body check; in 2 by home clearance, in 1 by the placed-beaker check.
- **The +30 cm up / 0 back mount gives 0% because the hands and the near corners of the beaker and hotplate fall below the lower edge of the image.** Raising the camera at the same 50 degree tilt moves every low point down in the picture. The low points are close to the camera, so they move the most. Every one of the 18,522 view-stage stances is limited by the bottom edge at +30 cm. Moving the camera back as well (+10 up / +20 back) keeps them inside.
- **Caveat on every count:** the arm check is still the reach-map proxy, so each pass count is an upper bound (see Method notes).

## Image shapes (the vertical and horizontal field)

| Setting | Vertical field | Horizontal field | Image |
|---|---|---|---|
| 16:9, as now | 55.0 deg | 85.6 deg | 640x360 |
| 4:3, same horizontal field | 69.2 deg | 85.6 deg | 640x480 (taller) |
| 4:3, same vertical field | 55.0 deg | 69.2 deg | 640x480 (narrower) |

Horizontal field for the 4:3 same-V case: 2 atan(tan(27.5 deg) x 4/3) = 69.2 deg. Vertical field for the 4:3 same-H case: 2 atan(tan(42.8 deg) x 3/4) = 69.2 deg. The focal length in pixels is 320 / tan(H/2) in both 4:3 settings, so the 4:3 same-H setting gives the same pixel width per stance as 16:9.

## Hardware tables (640x480, both sides combined)

Same definitions as b0ceb3a: each cell counts the stances that pass every calculated check (body, home clearance, placed beaker, view, path-in). PASS n: n stances pass. FAIL 0: stances reach the view check but none pass. ARM: no stance reaches the view check (both sides).

### Table A: 16:9 current mount (baseline, reproduces b0ceb3a)

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 1436 | PASS 1205 | PASS 872 | PASS 339 | PASS 27 |
| 15 | PASS 1021 | PASS 886 | PASS 662 | PASS 238 | PASS 12 |
| 20 | PASS 642 | PASS 572 | PASS 448 | PASS 157 | PASS 6 |
| 25 | PASS 355 | PASS 331 | PASS 259 | PASS 82 | PASS 1 |
| 30 | PASS 162 | PASS 158 | PASS 129 | PASS 41 | ARM |
| 35 | PASS 54 | PASS 53 | PASS 39 | PASS 9 | ARM |
| 40 | PASS 9 | PASS 9 | PASS 5 | FAIL 0 | ARM |
| 45 | FAIL 0 | FAIL 0 | FAIL 0 | ARM | ARM |
| 50 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 55 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 60 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |

### Table B: 4:3, same horizontal field (85.6 deg), current mount

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 1891 | PASS 1496 | PASS 894 | PASS 339 | PASS 27 |
| 15 | PASS 1381 | PASS 1129 | PASS 681 | PASS 238 | PASS 12 |
| 20 | PASS 902 | PASS 761 | PASS 466 | PASS 157 | PASS 6 |
| 25 | PASS 517 | PASS 459 | PASS 271 | PASS 82 | PASS 1 |
| 30 | PASS 253 | PASS 234 | PASS 135 | PASS 41 | ARM |
| 35 | PASS 102 | PASS 98 | PASS 39 | PASS 9 | ARM |
| 40 | PASS 33 | PASS 33 | PASS 5 | FAIL 0 | ARM |
| 45 | PASS 5 | PASS 5 | FAIL 0 | ARM | ARM |
| 50 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 55 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 60 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |

### Table C: 4:3, same horizontal field (85.6 deg), mount 10 cm up / 20 cm back

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 2637 | PASS 1651 | PASS 894 | PASS 339 | PASS 27 |
| 15 | PASS 2067 | PASS 1279 | PASS 681 | PASS 238 | PASS 12 |
| 20 | PASS 1528 | PASS 919 | PASS 481 | PASS 164 | PASS 6 |
| 25 | PASS 1099 | PASS 650 | PASS 326 | PASS 104 | PASS 1 |
| 30 | PASS 793 | PASS 475 | PASS 230 | PASS 66 | ARM |
| 35 | PASS 531 | PASS 310 | PASS 131 | PASS 30 | ARM |
| 40 | PASS 242 | PASS 126 | PASS 34 | PASS 7 | ARM |
| 45 | PASS 100 | PASS 41 | PASS 6 | ARM | ARM |
| 50 | PASS 39 | PASS 13 | ARM | ARM | ARM |
| 55 | PASS 12 | PASS 6 | ARM | ARM | ARM |
| 60 | PASS 2 | PASS 1 | ARM | ARM | ARM |

### Table D: 4:3, same vertical field (55 deg), current mount

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 1160 | PASS 978 | PASS 699 | PASS 241 | PASS 19 |
| 15 | PASS 632 | PASS 548 | PASS 404 | PASS 111 | PASS 5 |
| 20 | PASS 235 | PASS 200 | PASS 143 | PASS 28 | FAIL 0 |
| 25 | PASS 48 | PASS 38 | PASS 26 | FAIL 0 | FAIL 0 |
| 30 | PASS 3 | PASS 3 | PASS 2 | FAIL 0 | ARM |
| 35 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | ARM |
| 40 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | ARM |
| 45 | FAIL 0 | FAIL 0 | FAIL 0 | ARM | ARM |
| 50 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 55 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |
| 60 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |

### Table E: 4:3, same vertical field (55 deg), mount 10 cm up / 20 cm back

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 2401 | PASS 1641 | PASS 894 | PASS 339 | PASS 27 |
| 15 | PASS 1831 | PASS 1258 | PASS 681 | PASS 238 | PASS 12 |
| 20 | PASS 1319 | PASS 899 | PASS 481 | PASS 164 | PASS 6 |
| 25 | PASS 876 | PASS 615 | PASS 311 | PASS 95 | PASS 1 |
| 30 | PASS 534 | PASS 385 | PASS 172 | PASS 46 | ARM |
| 35 | PASS 278 | PASS 197 | PASS 66 | PASS 16 | ARM |
| 40 | PASS 97 | PASS 59 | PASS 7 | PASS 1 | ARM |
| 45 | PASS 35 | PASS 17 | FAIL 0 | ARM | ARM |
| 50 | PASS 8 | PASS 3 | ARM | ARM | ARM |
| 55 | PASS 2 | FAIL 0 | ARM | ARM | ARM |
| 60 | FAIL 0 | FAIL 0 | ARM | ARM | ARM |

![Hardware tables](20261206_1330_camera_shape_followup_files/fig1_hardware_tables_4x3.png)

## Beaker pixel width (passing stances only)

Width is 70 mm times the focal length in pixels, divided by the distance from the camera to the beaker centre. The median and minimum are taken over the passing stances of each setting and mount.

| setting | mount | passing_stances | beaker_px_median | beaker_px_min | under_20px_stances |
|---|---|---|---|---|---|
| 16x9 | up 0 back 0 | 10219 | 41.1 | 35.0 | 0 |
| 16x9 | up 10 back 20 | 16973 | 31.1 | 27.0 | 0 |
| 16x9 | up 30 back 0 | 0 |  |  |  |
| 16x9 | up 20 back 0 | 8845 | 32.7 | 28.8 | 0 |
| 16x9 | up 10 back 0 | 9906 | 36.5 | 31.5 | 0 |
| 4x3H | up 0 back 0 | 12702 | 41.5 | 35.0 | 0 |
| 4x3H | up 10 back 20 | 18298 | 31.2 | 27.0 | 0 |
| 4x3H | up 30 back 0 | 11829 | 29.8 | 26.3 | 0 |
| 4x3H | up 20 back 0 | 12577 | 32.9 | 28.7 | 0 |
| 4x3H | up 10 back 0 | 13148 | 36.8 | 31.5 | 0 |
| 4x3V | up 0 back 0 | 5523 | 54.4 | 46.7 | 0 |
| 4x3V | up 10 back 20 | 16012 | 41.4 | 36.0 | 0 |
| 4x3V | up 30 back 0 | 0 |  |  |  |
| 4x3V | up 20 back 0 | 7559 | 43.3 | 38.4 | 0 |
| 4x3V | up 10 back 0 | 6959 | 48.1 | 42.0 | 0 |

The 4:3 same-H rows give the same width per stance as 16:9. The narrower 4:3 same-V picture makes the beaker about a third bigger per stance (focal length ratio 1.33).

## Why the wide cells fail before the camera

Cells in which no stance reaches the view check (ARM in the tables above). They are the same in all settings, because the view check is only reached after the earlier checks. The funnel below is per layout (both sides listed), from the grid JSON: all grid points, then reach beaker, then reach hotplate (pair survivors), then body, home clearance and placed beaker in the grid's own order. Home clearance and placed beaker are only tested on stances that pass body, so the funnel runs in that order. The check that removes the last stances is the last one that takes the count from above zero to zero.

| gap_cm | depth_cm | side | grid_points | removed_by_reach_beaker | removed_by_reach_hotplate | removed_by_body | removed_by_home | removed_by_placed | stances_left_for_view | last_check_removing_stances |
|---|---|---|---|---|---|---|---|---|---|---|
| 50 | 30 | beaker_left | 90090 | 79977 | 9102 | 1009 | 1 | 1 | 0 | placed beaker |
| 50 | 30 | beaker_right | 90090 | 84037 | 5053 | 995 | 5 | 0 | 0 | home |
| 55 | 30 | beaker_left | 90090 | 79915 | 9396 | 779 | 0 | 0 | 0 | body |
| 55 | 30 | beaker_right | 90090 | 84132 | 5184 | 774 | 0 | 0 | 0 | body |
| 60 | 30 | beaker_left | 90090 | 79811 | 9684 | 595 | 0 | 0 | 0 | body |
| 60 | 30 | beaker_right | 90090 | 84146 | 5350 | 594 | 0 | 0 | 0 | body |
| 45 | 40 | beaker_left | 90090 | 80754 | 8191 | 1142 | 3 | 0 | 0 | home |
| 45 | 40 | beaker_right | 90090 | 85520 | 3429 | 1141 | 0 | 0 | 0 | body |
| 50 | 40 | beaker_left | 90090 | 80659 | 8496 | 935 | 0 | 0 | 0 | body |
| 50 | 40 | beaker_right | 90090 | 85595 | 3540 | 955 | 0 | 0 | 0 | body |
| 55 | 40 | beaker_left | 90090 | 80573 | 8771 | 746 | 0 | 0 | 0 | body |
| 55 | 40 | beaker_right | 90090 | 85670 | 3663 | 757 | 0 | 0 | 0 | body |
| 60 | 40 | beaker_left | 90090 | 80453 | 9055 | 582 | 0 | 0 | 0 | body |
| 60 | 40 | beaker_right | 90090 | 85671 | 3827 | 592 | 0 | 0 | 0 | body |
| 30 | 50 | beaker_left | 90090 | 81975 | 6185 | 1930 | 0 | 0 | 0 | body |
| 30 | 50 | beaker_right | 90090 | 86440 | 1977 | 1673 | 0 | 0 | 0 | body |
| 35 | 50 | beaker_left | 90090 | 81919 | 6734 | 1437 | 0 | 0 | 0 | body |
| 35 | 50 | beaker_right | 90090 | 86710 | 2144 | 1236 | 0 | 0 | 0 | body |
| 40 | 50 | beaker_left | 90090 | 81826 | 7186 | 1078 | 0 | 0 | 0 | body |
| 40 | 50 | beaker_right | 90090 | 86952 | 2165 | 973 | 0 | 0 | 0 | body |
| 45 | 50 | beaker_left | 90090 | 81725 | 7545 | 820 | 0 | 0 | 0 | body |
| 45 | 50 | beaker_right | 90090 | 87157 | 2165 | 768 | 0 | 0 | 0 | body |
| 50 | 50 | beaker_left | 90090 | 81630 | 7831 | 629 | 0 | 0 | 0 | body |
| 50 | 50 | beaker_right | 90090 | 87255 | 2198 | 637 | 0 | 0 | 0 | body |
| 55 | 50 | beaker_left | 90090 | 81525 | 8077 | 488 | 0 | 0 | 0 | body |
| 55 | 50 | beaker_right | 90090 | 87340 | 2249 | 501 | 0 | 0 | 0 | body |
| 60 | 50 | beaker_left | 90090 | 81410 | 8314 | 366 | 0 | 0 | 0 | body |
| 60 | 50 | beaker_right | 90090 | 87372 | 2326 | 392 | 0 | 0 | 0 | body |

In these 28 layouts, the body check removes the last stances in 25, home clearance in 2 and the placed-beaker check in 1. No camera setting in this follow-up changes these cells. I did not check which robot part or scene object the body check blocks in these layouts; the under-bench check in b0ceb3a named the torso base against the bench top.

## Mount +30 cm up / 0 back gave 0%

**Result.** Of 18,522 view-stage stances, 0 pass at +30 cm up with no move back. At 0, +10, +20 cm up the pass counts are 10,219, 9,906 and 8,845 (16:9, all checks). The median of the worst-point margin falls from 0.117 to 0.047 at +30 cm.

**Which point limits it.** At +30 cm, every one of the 18,522 view-stage stances is limited by the bottom edge of the image. The limiting points are the two grippers (9,028 stances), the beaker corners (5,347) and the hotplate corners (4,147).

| lim | edge | stances |
|---|---|---|
| left_gripper_hand | v:bottom | 4984 |
| right_gripper_hand | v:bottom | 4044 |
| beaker_corner2 | v:bottom | 2789 |
| hotplate_corner2 | v:bottom | 2395 |
| beaker_corner6 | v:bottom | 2253 |
| hotplate_corner6 | v:bottom | 1092 |
| hotplate_corner3 | v:bottom | 455 |
| hotplate_corner7 | v:bottom | 205 |
| beaker_corner3 | v:bottom | 202 |
| beaker_corner7 | v:bottom | 103 |

**Why.** The camera keeps its 50 degree tilt. Raising it 30 cm moves the whole picture down relative to the scene, so low points, which are close to the camera, move toward the bottom edge fastest. The 10 % rule means every point must sit within 80 % of the half-height of the image. Measured as a share of the half-height from the centre line (v = -1 is the bottom edge), the first stance of layout 0 gives this:

| Point | 0 cm up | +10 cm | +20 cm | +30 cm |
|---|---|---|---|---|
| left gripper hand | -0.46 | -0.65 | -0.79 | -0.89 |
| hotplate corner 2 | -0.62 | -0.75 | -0.85 | -0.93 |
| beaker corner 2 | +0.12 | -0.06 | -0.20 | -0.32 |

The 10 % rule allows |v| up to 0.80. The hands cross it between +20 and +30 cm, and at +30 cm all of them are past it. Each 10 cm of rise moves a low point by 0.10 to 0.19 of the half-height, less at each step. The +10 up / +20 back mount keeps the hands inside the picture for 16,973 stances; I did not compute the angles for that mount separately.

![Mount +30 cm limit](20261206_1330_camera_shape_followup_files/fig2_mount30_limit.png)

**Checked in the simulation.** The analytic projection was checked against the simulation's own camera by moving the eagle camera body in the model (in memory only; restored afterwards). Two stances in each of the 76 layouts that have view-stage stances (146 stances in all), for +30 cm up and +10 up / +20 back: 292 checks in total. The simulation and the analytic projection agree to the 6th decimal place in all of them (`model_check_summary.md`).

| mount | checks | max_diff | median_diff | max_cam_shift_m |
|---|---|---|---|---|
| u10_b20 | 146 | 0.0 | 0.0 | 0.2236 |
| u30_b0 | 146 | 0.0 | 0.0 | 0.3 |

![Mount pass share](20261206_1330_camera_shape_followup_files/fig3_mount_pass_share_16x9.png)

Mount effect on the 16:9 current-lens view check. The +30 cm bar is zero for every stance.

## Method notes and caveats

- **Upper bounds.** Each pass count uses the reach-map proxy for the arm, not exact IK. As in b0ceb3a, exact IK agreed on 92 of 172 sampled passes (53 %). Occlusion (render-based) and wrist cameras are not computed.
- **Two borderline stances.** Two stances in layouts 011 and 033 sit at the 10 % line (view margin 0.1000 in the grid's rounding). The grid's verdict (fail) is kept for the 16:9 current table, so it reproduces b0ceb3a exactly (10,219). The 4:3 and mount counts use the analytic margin, which gives a pass for those two; this changes at most 2 stances in any table.
- **Process note.** The first model check moved the camera body but did not refresh the camera pose, so its simulation values were wrong (the same value for every mount). The check was rerun with the camera pose refreshed (`model_check_fix.py`, 292 checks, all agree). The same fix is now in `followup.py`. The `model_checks.json` in the follow-up folder is the corrected one.
- **Mounts not in this follow-up.** The back-only mounts (10 and 20 cm back, no rise) and the 100-degree lens are not in this run. They are part of the option charts, which are the next task.
- **Per-stance numbers.** Each row of the follow-up (`followup/layout_NNN.csv`) gives, for every setting and mount, the smallest margin, the limiting point and edge, the points closer than 0.05 m, the beaker width and the pass flag.

## Files

- Report: `docs/reports/20261206_1330_camera_shape_followup.md`
- Figures: `docs/reports/20261206_1330_camera_shape_followup_files/` (fig1 hardware tables, fig2 +30 cm limit, fig3 mount pass share)
- Raw data (outside the repo): `~/runs/camera_study/followup/` (per layout), `~/runs/camera_study/followup_tables/`, `~/runs/camera_study/followup/model_checks.json`
