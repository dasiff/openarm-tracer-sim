# Camera and pedestal study on a systematic grid (calculation only)

Date: 2026-12-04, 18:53. Brief: 5eea, with David's answers of 2026-12-04 (under-bench row; instruments and loose furniture out of the world; no clearance rule; path-in as its own column).
Scope: read-only. Geometry, forward kinematics, camera projection, the reach proxy, nominal IK checks and the home-clearance function. No physics, no episodes, no renders. Nothing in `src/`, config or tests was changed. Scripts and raw tables are in `~/runs/camera_study/` (outside the repo). Nothing has been pushed.

## Summary

- **The current camera can see the task only in a narrow band of setups.** Across the 110-layout grid, 10,219 stances pass every calculated check (body, home clearance, placed beaker, view). They fall in 59 of 110 layouts, and almost all of them are at 10 to 40 cm depth with a gap of 40 cm or less. At 50 cm depth only 46 stances pass, and none at gaps of 30 cm or more.
- **The under-bench option does not help.** Its extra spots fail the body check everywhere (0 of 242,145 under-bench stances pass). The blocking part is the torso base, `openarm_body_link0`, which meets the bench top. The sampler region itself has no under-bench spots.
- **The cheapest fixes, where they work at all:** a tilt to 45 or 65 degrees (the current camera is at 50), or a camera mount moved back 20 cm (and up 0 to 10 cm). A wider lens helps some stances, but the median need at 10 cm depth is 62 degrees vertical (against 55 today). Cells at 50 cm depth and at the wide gaps have no stance that reaches the view check, and no change here rescues them.
- **The beaker is never too small to see** (the smallest is 35 px against the 20 px flag), so width is not the limit.
- **Caveat on every pass count:** the arm check is a reach-map proxy, not full IK. In a sample of 172 exact IK checks of calculated passes, only 92 (53%) also pass exact IK. The counts in this report are therefore upper bounds. Occlusion and wrist cameras are not computed (see Scope).
- **The study world agrees with the real runs:** 1,168 of 1,193 recorded candidates (98%) from the 30-layout batch get the same first failing cheap check here. Home-clearance values agree to within 0.8 mm.

## Scope, and what was not computed

| Item | Status |
|---|---|
| 1 current camera and view check | computed (facts from config; margins re-checked against the code) |
| 2 baseline grid | computed, proxy IK (upper bound, see caveat) |
| 3 pedestal range | computed, with the under-bench row |
| 4 wider lens and tilt | computed |
| 5 pan | computed |
| 6 mounts | computed; self-occlusion by ray casting against the home-pose arm geoms (not a render) |
| 7 two stances | computed from the view margins of each object (the body, home and placed checks are whole-robot) |
| 8 wrist cameras at pre-grasp and pre-place | **not computed.** It needs the solved arm joints at each stance, and the exact-IK sample did not keep them. Proposed next step: rerun exact IK on the calculated passes and store the joints. |
| 9 beaker pixel width | computed (formula from the 70 mm outer diameter and the camera's focal length in pixels) |
| 10 reach and IK by height | reach proxy computed for every stance; exact IK on a sample of 172. Earlier IK results are cited from the 30-layout reports (see Item 10) |
| 11 cross-check with the 30 real layouts | computed for all 1,193 recorded candidates with a verdict |
| 12 hardware summary | computed from the grid; each pass count is an upper bound |
| occlusion (render-based) | **not computed** (calculation only). The 23 recorded occlusion failures are listed separately in Item 11. |

## Study world (what is in the model)

- **Removed:** every free-moving body other than the robot base and the task beaker. That is the bench-top instruments (microscope, balance scale, test-tube rack with tubes, Erlenmeyer flask, graduated cylinder, bunsen burner) and the loose furniture (lab stool, waste bin, rolling cart, fire extinguisher). Ten bodies, 57 down to 47. The bunsen burner is free-jointed in the model, so it is treated as loose; an earlier note in this session had it as fixed, and that note was wrong.
- **Kept:** bench top and its four legs, back counter, hood, safety station, storage cabinet, faucet, gas knobs, shelf bottles, walls, and the task hotplate and beaker.
- **Check that removing the loose bodies changes nothing for the stances checked:** on layout 2, candidates 7, 68 and 93, home clearance is identical with and without the removed bodies (`home_test.py`).
- **Bench legs and the centre of the grid:** the legs sit at x = ±2.0 m, y = ±0.7 m (leg centres). The longest span between legs is 4.0 m along each long side, from x = −2.0 to +2.0 m. The grid is centred on that span at x = 0. Front (robot-side) edge at y = +0.8 m; depth is measured from it.
- **No clearance rule.** The layouts are placed with the objects on the top; none overhang the edge (`on_top` is true for all 110).

## Grid definition (what was computed)

- **Layouts:** depth 10, 20, 30, 40 and 50 cm from the front edge (5); edge-to-edge gap 10 to 60 cm in 5 cm steps (11); beaker at +x or −x of the hotplate (2). That is 110 layouts, each with the pair centred at x = 0.
- **Spots:** a 5 cm grid over x ∈ [−1.6, 1.6] m and y ∈ [0.30, 1.30] m. Two sets: the sampler region (the stance sampler's own margin, 0.0301 m outward from the edge; 650 spots), and the under-bench option (margin −0.5 m, so spots up to 0.5 m under the top; 715 more spots). The under-bench option is its own row in Items 2, 3, 7 and 12.
- **Headings:** toward the pair centre, and ±15 degrees (3 headings).
- **Pedestal heights:** 0.00 to 0.40 m in 0.02 m steps, plus 0.418 m (22 heights).
- **Grid size:** 9,909,900 stances in total (110 × 90,090).
- **Reach proxy (the nominal IK):** the voxel reach maps `data/reach_map` (the stance search's maps) must reach a grasp-band point of the beaker and one of the hotplate. This removes 9,626,931 of the 9,909,900 stances before any collision check. The grid's exact IK is replaced by this proxy (see caveat).
- **Checks, in order, for each survivor:** body (base and arms against the scene, `body_clearance` 0.0 mm, `src/full_check.py`), home clearance (≥ 20 mm, `home_min_clearance`), placed beaker (≥ 20 mm, `placed_beaker_min_clearance`), view (≥ 10 % margin, `view_min_margin`, `src/task_config.py` STANCE_REQUIREMENTS). The first failing check is recorded. Path-in (`path_in_margin_m` 0.01 m, `path_in_heading_err_deg` 1.0°) is its own column, computed for every stance that passes the others.
- **Calculated pass:** all four checks pass. Path-in was then checked on those stances: 0 of the 10,219 calculated passes fail path-in.

## Item 1: the current camera and view check

Source: `src/robot_specs.py` lines 187–209 and 238–272; `src/eagle_view.py` (NEAR_DEPTH 0.05 m); `src/task_config.py` STANCE_REQUIREMENTS (`view_min_margin` 0.10).

| Quantity | Value | Config key |
|---|---|---|
| Mount, in `openarm_body_link0` frame | (0.03, 0.00, 0.9055) m | `EAGLE_MOUNT["pos"]` |
| Pitch, down from horizontal | 50 deg | `EAGLE_MOUNT["pitch_deg"]` |
| Vertical field of view | 55 deg | `EAGLE_FOVY_DEG` |
| Resolution | 640 × 360 | `EAGLE_RESOLUTION` |
| Horizontal field of view (from aspect) | 85.6 deg | derived |
| Required margin | 10 % of the image to each edge | `view_min_margin` |
| Near limit | 0.05 m (closer counts as not visible) | `NEAR_DEPTH` |

The variants script reproduces the margins from `src/eagle_view.view_margins` on every stance, with a largest difference of 0.00.

## Item 2: baseline grid

Counts by depth and side. Each stance is counted once, at the first check it fails. `calc_pass` is the number that passes every calculated check; `layouts_with_pass` counts layouts with at least one.

| depth_m | side | layouts | grid_stances | reach_survivors | fail_body | fail_home | fail_placed | fail_view | calc_pass | layouts_with_pass |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.10 | beaker_left | 11 | 990990 | 34720 | 26537 | 1551 | 1813 | 2892 | 1927 | 7 |
| 0.10 | beaker_right | 11 | 990990 | 34403 | 26117 | 2458 | 1373 | 2703 | 1752 | 7 |
| 0.20 | beaker_left | 11 | 990990 | 33042 | 28303 | 980 | 789 | 1243 | 1727 | 7 |
| 0.20 | beaker_right | 11 | 990990 | 32185 | 27779 | 1293 | 612 | 1014 | 1487 | 7 |
| 0.30 | beaker_left | 11 | 990990 | 30411 | 28133 | 535 | 118 | 141 | 1484 | 7 |
| 0.30 | beaker_right | 11 | 990990 | 29086 | 27329 | 454 | 145 | 228 | 930 | 7 |
| 0.40 | beaker_left | 11 | 990990 | 25922 | 25165 | 164 | 0 | 22 | 571 | 6 |
| 0.40 | beaker_right | 11 | 990990 | 24395 | 23910 | 130 | 0 | 60 | 295 | 5 |
| 0.50 | beaker_left | 11 | 990990 | 20361 | 20305 | 19 | 0 | 0 | 37 | 4 |
| 0.50 | beaker_right | 11 | 990990 | 18444 | 18426 | 9 | 0 | 0 | 9 | 2 |

Under-bench option (its own row):

| depth_m | calc-pass stances from sampler spots | calc-pass stances from under-bench spots |
|---|---|---|
| 0.10 | 3679.00 | 0.00 |
| 0.20 | 3214.00 | 0.00 |
| 0.30 | 2414.00 | 0.00 |
| 0.40 | 866.00 | 0.00 |
| 0.50 | 46.00 | 0.00 |

Under-bench spots fail the body check everywhere: 0 of 242,145 under-bench stances pass, and the median penetration is −280 mm. A sample of 240 under-bench stances (`under_pair.py`) shows the blocking pair in 239 cases as `openarm_body_link0` against `bench_top`; the other case is `openarm_right_link5` against `task_hotplate_base`. So the torso base meets the bench top when the base goes under it, at any pedestal height.

## Item 3: pedestal height range

Calculated-pass heights per layout (pedestal in metres; only layouts with a pass are listed).

| depth_m | side | gap_m | passing | q_min | q_max |
|---|---|---|---|---|---|
| 0.100 | beaker_left | 0.100 | 760 | 0.000 | 0.280 |
| 0.100 | beaker_left | 0.150 | 515 | 0.000 | 0.280 |
| 0.100 | beaker_left | 0.200 | 321 | 0.000 | 0.280 |
| 0.100 | beaker_left | 0.250 | 192 | 0.000 | 0.260 |
| 0.100 | beaker_left | 0.300 | 104 | 0.000 | 0.260 |
| 0.100 | beaker_left | 0.350 | 32 | 0.020 | 0.220 |
| 0.100 | beaker_left | 0.400 | 3 | 0.120 | 0.180 |
| 0.100 | beaker_right | 0.100 | 676 | 0.000 | 0.260 |
| 0.100 | beaker_right | 0.150 | 506 | 0.000 | 0.260 |
| 0.100 | beaker_right | 0.200 | 321 | 0.000 | 0.260 |
| 0.100 | beaker_right | 0.250 | 163 | 0.040 | 0.240 |
| 0.100 | beaker_right | 0.300 | 58 | 0.040 | 0.240 |
| 0.100 | beaker_right | 0.350 | 22 | 0.120 | 0.220 |
| 0.100 | beaker_right | 0.400 | 6 | 0.120 | 0.180 |
| 0.200 | beaker_left | 0.100 | 663 | 0.000 | 0.280 |
| 0.200 | beaker_left | 0.150 | 460 | 0.000 | 0.280 |
| 0.200 | beaker_left | 0.200 | 289 | 0.000 | 0.280 |
| 0.200 | beaker_left | 0.250 | 181 | 0.000 | 0.260 |
| 0.200 | beaker_left | 0.300 | 100 | 0.020 | 0.260 |
| 0.200 | beaker_left | 0.350 | 31 | 0.060 | 0.220 |
| 0.200 | beaker_left | 0.400 | 3 | 0.120 | 0.180 |
| 0.200 | beaker_right | 0.100 | 542 | 0.000 | 0.260 |
| 0.200 | beaker_right | 0.150 | 426 | 0.000 | 0.260 |
| 0.200 | beaker_right | 0.200 | 283 | 0.020 | 0.260 |
| 0.200 | beaker_right | 0.250 | 150 | 0.040 | 0.240 |
| 0.200 | beaker_right | 0.300 | 58 | 0.040 | 0.240 |
| 0.200 | beaker_right | 0.350 | 22 | 0.120 | 0.220 |
| 0.200 | beaker_right | 0.400 | 6 | 0.120 | 0.180 |
| 0.300 | beaker_left | 0.100 | 529 | 0.020 | 0.280 |
| 0.300 | beaker_left | 0.150 | 390 | 0.020 | 0.280 |
| 0.300 | beaker_left | 0.200 | 265 | 0.020 | 0.280 |
| 0.300 | beaker_left | 0.250 | 167 | 0.020 | 0.260 |
| 0.300 | beaker_left | 0.300 | 99 | 0.040 | 0.260 |
| 0.300 | beaker_left | 0.350 | 31 | 0.060 | 0.220 |
| 0.300 | beaker_left | 0.400 | 3 | 0.120 | 0.180 |
| 0.300 | beaker_right | 0.100 | 343 | 0.020 | 0.240 |
| 0.300 | beaker_right | 0.150 | 272 | 0.020 | 0.240 |
| 0.300 | beaker_right | 0.200 | 183 | 0.040 | 0.220 |
| 0.300 | beaker_right | 0.250 | 92 | 0.040 | 0.220 |
| 0.300 | beaker_right | 0.300 | 30 | 0.060 | 0.200 |
| 0.300 | beaker_right | 0.350 | 8 | 0.120 | 0.200 |
| 0.300 | beaker_right | 0.400 | 2 | 0.160 | 0.180 |
| 0.400 | beaker_left | 0.100 | 208 | 0.040 | 0.240 |
| 0.400 | beaker_left | 0.150 | 148 | 0.040 | 0.220 |
| 0.400 | beaker_left | 0.200 | 105 | 0.040 | 0.200 |
| 0.400 | beaker_left | 0.250 | 63 | 0.040 | 0.200 |
| 0.400 | beaker_left | 0.300 | 38 | 0.040 | 0.160 |
| 0.400 | beaker_left | 0.350 | 9 | 0.060 | 0.140 |
| 0.400 | beaker_right | 0.100 | 131 | 0.040 | 0.180 |
| 0.400 | beaker_right | 0.150 | 90 | 0.040 | 0.180 |
| 0.400 | beaker_right | 0.200 | 52 | 0.040 | 0.160 |
| 0.400 | beaker_right | 0.250 | 19 | 0.060 | 0.160 |
| 0.400 | beaker_right | 0.300 | 3 | 0.100 | 0.120 |
| 0.500 | beaker_left | 0.100 | 19 | 0.040 | 0.120 |
| 0.500 | beaker_left | 0.150 | 11 | 0.040 | 0.100 |
| 0.500 | beaker_left | 0.200 | 6 | 0.040 | 0.080 |
| 0.500 | beaker_left | 0.250 | 1 | 0.040 | 0.040 |
| 0.500 | beaker_right | 0.100 | 8 | 0.040 | 0.080 |
| 0.500 | beaker_right | 0.150 | 1 | 0.040 | 0.040 |

By depth and spot type:

| depth_m | spot_type | passing | q_min | q_max |
|---|---|---|---|---|
| 0.100 | sampler | 3679 | 0.000 | 0.280 |
| 0.200 | sampler | 3214 | 0.000 | 0.280 |
| 0.300 | sampler | 2414 | 0.020 | 0.280 |
| 0.400 | sampler | 866 | 0.040 | 0.240 |
| 0.500 | sampler | 46 | 0.040 | 0.120 |

## Item 4: wider lens and tilt

Lens: the smallest vertical field of view at which every point has a margin of at least 10 % (and at least 0 %). Horizontal field of view follows from the 640 × 360 aspect. The current lens is 55 deg.

| depth_m | view_stage | view_pass_v55 | minV_m10_p50 | minV_m10_p90 | minV_m10_min | minV_m0_p50 | minV_m0_min |
|---|---|---|---|---|---|---|---|
| 0.1 | 9274.0 | 3680.0 | 62.0 | 93.0 | 35.0 | 51.0 | 28.0 |
| 0.2 | 5471.0 | 3215.0 | 53.0 | 74.0 | 35.0 | 43.0 | 28.0 |
| 0.3 | 2783.0 | 2414.0 | 47.0 | 57.0 | 35.0 | 38.0 | 28.0 |
| 0.4 | 948.0 | 866.0 | 46.0 | 55.0 | 35.0 | 37.0 | 28.0 |
| 0.5 | 46.0 | 46.0 | 46.0 | 48.0 | 38.0 | 37.0 | 31.0 |

Figure 2 shows the distribution. At 10 cm depth the median needed is 62 deg, against 55 today. At 30 cm it is 47 deg.

Tilt: the pitch of the eagle camera (50 deg today), with the same 55 deg lens. Share of the view-stage stances (those that pass body, home and placed) that pass at each pitch:

| pitch_deg | stances_passing_view | share_of_view_stage |
|---|---|---|
| 35.000 | 0.000 | 0.000 |
| 40.000 | 0.000 | 0.000 |
| 45.000 | 8204.000 | 0.443 |
| 50.000 | 10221.000 | 0.552 |
| 55.000 | 10950.000 | 0.591 |
| 60.000 | 9908.000 | 0.535 |
| 65.000 | 7693.000 | 0.415 |

Tilts of 35 and 40 deg pass nothing; 55 deg passes the most (59 % of view-stage stances).

## Item 5: pan

Pan turns the camera about the vertical axis. For each stance, the smallest turn at which the beaker alone, and the hotplate alone, are in view with a 10 % margin (2.5 deg steps, ±90 deg). The swing is the difference between those two turns.

| depth_m | stances | pan_beaker_median | pan_beaker_max | pan_hotplate_median | pan_hotplate_max | pan_swing_median | pan_swing_max |
|---|---|---|---|---|---|---|---|
| 0.1 | 9274.0 | 0.0 | 77.5 | 0.0 | 77.5 | 0.0 | 120.0 |
| 0.2 | 5471.0 | 0.0 | 55.0 | 0.0 | 57.5 | 0.0 | 57.5 |
| 0.3 | 2783.0 | 0.0 | 12.5 | 0.0 | 20.0 | 0.0 | 20.0 |
| 0.4 | 948.0 | 0.0 | 7.5 | 0.0 | 10.0 | 0.0 | 10.0 |
| 0.5 | 46.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |

The median pan needed is 0 deg (the pair is already in view), but at 10 cm depth the worst stances need up to 77.5 deg to see one object alone, and up to 120 deg of swing between the two.

## Item 6: mounts

The camera is moved up (world z) and back (torso −x), keeping its pitch and lens. The table gives the share of view-stage stances that pass the view check, and the median self-occlusion: the share of points whose ray from the camera first hits a home-pose arm geom (ray casting, not a render).

| up_m | back_m | stances_passing_view | share_of_view_stage | self_occlusion_median |
|---|---|---|---|---|
| 0.000 | 0.000 | 10221.000 | 0.552 | - |
| 0.000 | 0.100 | 13853.000 | 0.748 | 0.000 |
| 0.000 | 0.200 | 14467.000 | 0.781 | 0.083 |
| 0.100 | 0.000 | 9906.000 | 0.535 | 0.000 |
| 0.100 | 0.100 | 14035.000 | 0.758 | 0.000 |
| 0.100 | 0.200 | 16973.000 | 0.916 | 0.000 |
| 0.200 | 0.000 | 8845.000 | 0.478 | 0.000 |
| 0.200 | 0.100 | 12865.000 | 0.695 | 0.000 |
| 0.200 | 0.200 | 16287.000 | 0.879 | 0.000 |
| 0.300 | 0.000 | 0.000 | 0.000 | 0.000 |
| 0.300 | 0.100 | 11693.000 | 0.631 | 0.083 |
| 0.300 | 0.200 | 15299.000 | 0.826 | 0.000 |

The best offsets are +10 cm up with +20 cm back (92 % of view-stage stances) and +20 cm up with +20 cm back (88 %). A 30 cm rise without moving back passes nothing: the left hand point drops to a 0.035 margin at the stance checked (`mount_test.py`). The same stance passes at +10 cm up with +10 cm back (margin 0.164).

## Item 7: two stances (one per object) against one stance

For each depth, side and gap: whether one stance passes for both objects, and whether two stances (one that passes for the beaker alone, one for the hotplate alone) do.

| depth_m | layouts | one_stance_ok | two_stances_ok | under_bench_row |
|---|---|---|---|---|
| 0.10 | 20.00 | 14.00 | 16.00 | 0.00 |
| 0.20 | 20.00 | 14.00 | 16.00 | 0.00 |
| 0.30 | 16.00 | 14.00 | 14.00 | 0.00 |
| 0.40 | 14.00 | 11.00 | 11.00 | 0.00 |
| 0.50 | 6.00 | 6.00 | 6.00 | 0.00 |

Two stances add a little (16 of 20 layouts against 14 of 20 at 10 cm depth). The under-bench row gives no stances. Layouts without any view-stage stance are not counted.

## Item 8: wrist cameras at pre-grasp and pre-place

Not computed. The wrist camera's pose depends on the solved arm joints at each stance, and the exact-IK sample did not store them. The result of this item is therefore open.

## Item 9: beaker pixel width

Projected width of the 70 mm outer diameter, from the camera's focal length in pixels (`(H/2)/tan(V/2)` = 346 px at 55 deg) and the depth to the beaker's centre. The flag is under 20 px.

| depth_m | stances | beaker_px_min | beaker_px_median | beaker_px_max | under_20px |
|---|---|---|---|---|---|
| 0.1 | 9274.0 | 35.0 | 43.7 | 80.5 | 0.0 |
| 0.2 | 5471.0 | 35.0 | 42.0 | 71.2 | 0.0 |
| 0.3 | 2783.0 | 35.0 | 40.9 | 57.3 | 0.0 |
| 0.4 | 948.0 | 35.2 | 39.8 | 47.4 | 0.0 |
| 0.5 | 46.0 | 36.3 | 39.0 | 40.6 | 0.0 |

No stance is under 20 px. The beaker is 35 px at its smallest, and about 40 to 44 px at its median.

## Item 10: reach and IK by height

Counts over all 110 layouts and all headings, by pedestal height. The reach proxy is the voxel map check for both objects; "calc pass" is after the four calculated checks; the IK sample is the exact IK check (`FullCheck` `only="ik"`) on three calculated passes per layout.

| q | reach_pair | reach_beaker | reach_hotplate | calc_pass | ik_sample | ik_exact_ok |
|---|---|---|---|---|---|---|
| 0.00 | 25504.00 | 73583.00 | 86888.00 | 137.00 | 0.00 | 0.00 |
| 0.02 | 24643.00 | 70394.00 | 87003.00 | 312.00 | 12.00 | 7.00 |
| 0.04 | 23328.00 | 70476.00 | 84411.00 | 815.00 | 18.00 | 10.00 |
| 0.06 | 21706.00 | 74928.00 | 75781.00 | 1114.00 | 45.00 | 32.00 |
| 0.08 | 21870.00 | 76604.00 | 71818.00 | 1172.00 | 14.00 | 6.00 |
| 0.10 | 21272.00 | 74786.00 | 69672.00 | 1140.00 | 15.00 | 9.00 |
| 0.12 | 21771.00 | 71699.00 | 72139.00 | 1354.00 | 25.00 | 8.00 |
| 0.14 | 23417.00 | 68318.00 | 76699.00 | 1160.00 | 6.00 | 6.00 |
| 0.16 | 22276.00 | 64023.00 | 75460.00 | 983.00 | 11.00 | 3.00 |
| 0.18 | 20216.00 | 59237.00 | 73682.00 | 821.00 | 16.00 | 5.00 |
| 0.20 | 17450.00 | 53661.00 | 70264.00 | 565.00 | 5.00 | 5.00 |
| 0.22 | 14529.00 | 48005.00 | 66114.00 | 356.00 | 4.00 | 1.00 |
| 0.24 | 11216.00 | 40858.00 | 61932.00 | 193.00 | 1.00 | 0.00 |
| 0.26 | 7754.00 | 33031.00 | 56404.00 | 79.00 | 0.00 | 0.00 |
| 0.28 | 4572.00 | 23375.00 | 51303.00 | 18.00 | 0.00 | 0.00 |
| 0.30 | 1445.00 | 10867.00 | 44518.00 | 0.00 | 0.00 | 0.00 |
| 0.32 | 0.00 | 0.00 | 37099.00 | 0.00 | 0.00 | 0.00 |
| 0.34 | 0.00 | 0.00 | 28295.00 | 0.00 | 0.00 | 0.00 |
| 0.36 | 0.00 | 0.00 | 17511.00 | 0.00 | 0.00 | 0.00 |
| 0.38 | 0.00 | 0.00 | 561.00 | 0.00 | 0.00 | 0.00 |
| 0.40 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.42 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |

The reach proxy reaches both objects only up to about 0.30 m, and the calculated passes peak near 0.12 m. Of the 172 exact IK checks, the passing ones sit between 0.02 and 0.22 m. The earlier IK results are in `docs/reports/20261203_2302_layouts30_batch.md` (the batch and its pedestal pass) and `docs/reports/20261204_0410_layouts30_diagnosis.md` (rejections by check and gap). This report does not restate them.

## Item 11: cross-check against the 30 real layouts

The recorded candidates of the 30-layout batch (`~/runs/layouts30/`, status not `not_checked`) were re-evaluated in the study world, at the object positions of each run (`result.json`). Each recorded failure was compared at the height it failed at (the full check reports the failing height in its reason). Calculated groups: path-in, body, home clearance, placed beaker, view.

- Candidates checked: 1,193. Agree on the first failing calculated group (or both pass): **1,168 (98 %)**.
- Home-clearance values (162 pairs): mean difference 0.31 mm, largest 0.80 mm.
- View values: where both fail on view, the margins agree to the first decimal place (for example 6.1 % and 6.10 %).
- **Occlusion, listed separately:** 23 recorded candidates failed on occlusion ("something hides … in the eagle image"). Occlusion is render-based and is not computed here, so these are counted apart. The recorded reasons name no geom, so whether an instrument caused each one is not known. The instruments are among the occluders.
- **IK and place, listed separately:** 40 recorded failures on IK or the place window, and 3 dry-run failures. The calculation passes these groups as not checked, so they count as agreement.
- **Unresolved, 21 candidates:** the recorded run passed view but failed an IK-stage check at a neighbouring stance (`y−1` or `y+1`). At the candidate's stored height, the calculation fails view (margins −35 % to +9 %). The height at which the recorded check passed is not stored, so this cannot be checked from the record.
- **Other disagreements, 4:** one body margin (−0.0 mm against a limit of 0.0 mm), one home against body, one home against view, one placed against home. Each is at the edge of its limit.
- **No disagreement is attributed to an instrument.** No recorded reason in the cheap groups names an instrument or loose body.

Full confusion (recorded first failing group against calculated first failing group):

| Recorded \ calculated | body | home | placed | view | pass |
|---|---|---|---|---|---|
| body | 164 | | | | 1 |
| home | 1 | 161 | | 1 | |
| placed | | 1 | 56 | | |
| view | | | | 714 | |
| ik_or_place | | | | 21 | 40 |
| occlusion | | | | | 23 |
| dry_run | | | | | 3 |
| pass | | | | | 7 |

## Item 12: hardware summary

Gap (rows) by depth (columns). "PASS n" means n calculated-pass stances across both sides; "FAIL 0" means none. Every pass is an upper bound (see caveat).

| gap_cm | 10 cm | 20 cm | 30 cm | 40 cm | 50 cm |
|---|---|---|---|---|---|
| 10 | PASS 1436 | PASS 1205 | PASS 872 | PASS 339 | PASS 27 |
| 15 | PASS 1021 | PASS 886 | PASS 662 | PASS 238 | PASS 12 |
| 20 | PASS 642 | PASS 572 | PASS 448 | PASS 157 | PASS 6 |
| 25 | PASS 355 | PASS 331 | PASS 259 | PASS 82 | PASS 1 |
| 30 | PASS 162 | PASS 158 | PASS 129 | PASS 41 | FAIL 0 |
| 35 | PASS 54 | PASS 53 | PASS 39 | PASS 9 | FAIL 0 |
| 40 | PASS 9 | PASS 9 | PASS 5 | FAIL 0 | FAIL 0 |
| 45 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 |
| 50 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 |
| 55 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 |
| 60 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 | FAIL 0 |

Cheapest change for each cell that fails at baseline, in this order: (1) base partly under the bench (none works); (2) tilt (the best pitch, with its stance count); (3) camera mount (the best offset); (4) wider lens (the smallest field of view that gives any pass). The counts are view-stage stances that pass with that one change:

| depth_cm | gap_cm | baseline | cheapest_change |
|---|---|---|---|
| 10 | 10 | pass | none needed |
| 10 | 15 | pass | none needed |
| 10 | 20 | pass | none needed |
| 10 | 25 | pass | none needed |
| 10 | 30 | pass | none needed |
| 10 | 35 | pass | none needed |
| 10 | 40 | pass | none needed |
| 10 | 45 | fail | tilt to 65 deg (14 stances) |
| 10 | 50 | fail | tilt to 65 deg (2 stances) |
| 10 | 55 | fail | mount u0_b20 (9 stances) |
| 10 | 60 | fail | mount u0_b20 (2 stances) |
| 20 | 10 | pass | none needed |
| 20 | 15 | pass | none needed |
| 20 | 20 | pass | none needed |
| 20 | 25 | pass | none needed |
| 20 | 30 | pass | none needed |
| 20 | 35 | pass | none needed |
| 20 | 40 | pass | none needed |
| 20 | 45 | fail | tilt to 65 deg (8 stances) |
| 20 | 50 | fail | tilt to 65 deg (1 stances) |
| 20 | 55 | fail | mount u0_b20 (6 stances) |
| 20 | 60 | fail | mount u0_b20 (1 stances) |
| 30 | 10 | pass | none needed |
| 30 | 15 | pass | none needed |
| 30 | 20 | pass | none needed |
| 30 | 25 | pass | none needed |
| 30 | 30 | pass | none needed |
| 30 | 35 | pass | none needed |
| 30 | 40 | pass | none needed |
| 30 | 45 | fail | mount u10_b10 (6 stances) |
| 30 | 50 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 30 | 55 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 30 | 60 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 40 | 10 | pass | none needed |
| 40 | 15 | pass | none needed |
| 40 | 20 | pass | none needed |
| 40 | 25 | pass | none needed |
| 40 | 30 | pass | none needed |
| 40 | 35 | pass | none needed |
| 40 | 40 | fail | tilt to 45 deg (1 stances) |
| 40 | 45 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 40 | 50 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 40 | 55 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 40 | 60 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 10 | pass | none needed |
| 50 | 15 | pass | none needed |
| 50 | 20 | pass | none needed |
| 50 | 25 | pass | none needed |
| 50 | 30 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 35 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 40 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 45 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 50 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 55 | fail | no stance at view (body, home or placed beaker fails everywhere) |
| 50 | 60 | fail | no stance at view (body, home or placed beaker fails everywhere) |

Pass matrix (counts by gap and depth and side):

| ('gap_m', '') | (0.1, 'beaker_left') | (0.1, 'beaker_right') | (0.2, 'beaker_left') | (0.2, 'beaker_right') | (0.3, 'beaker_left') | (0.3, 'beaker_right') | (0.4, 'beaker_left') | (0.4, 'beaker_right') | (0.5, 'beaker_left') | (0.5, 'beaker_right') |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.10 | 760.00 | 676.00 | 663.00 | 542.00 | 529.00 | 343.00 | 208.00 | 131.00 | 19.00 | 8.00 |
| 0.15 | 515.00 | 506.00 | 460.00 | 426.00 | 390.00 | 272.00 | 148.00 | 90.00 | 11.00 | 1.00 |
| 0.20 | 321.00 | 321.00 | 289.00 | 283.00 | 265.00 | 183.00 | 105.00 | 52.00 | 6.00 | 0.00 |
| 0.25 | 192.00 | 163.00 | 181.00 | 150.00 | 167.00 | 92.00 | 63.00 | 19.00 | 1.00 | 0.00 |
| 0.30 | 104.00 | 58.00 | 100.00 | 58.00 | 99.00 | 30.00 | 38.00 | 3.00 | 0.00 | 0.00 |
| 0.35 | 32.00 | 22.00 | 31.00 | 22.00 | 31.00 | 8.00 | 9.00 | 0.00 | 0.00 | 0.00 |
| 0.40 | 3.00 | 6.00 | 3.00 | 6.00 | 3.00 | 2.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.45 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.50 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.55 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| 0.60 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |

Pixel width: no stance is under 20 px (Item 9).

**Summary paragraph, for the hardware team.** With the current camera, the grid passes gaps up to 40 cm at 10 to 30 cm depth (the upper bound), up to 35 cm at 40 cm depth, and up to 25 cm at 50 cm depth. The cells that fail but have a stance at the view check need a tilt to 45 or 65 deg, or a camera mount moved back 20 cm (with up to 10 cm); both are a change to the eagle camera's mount, not to the software. Cells marked with no stance at view (for example 30 cm depth at 50 cm gap and wider) fail on body, home or placed-beaker checks before the camera matters. The wider lens helps only some stances: a 62 deg vertical field of view (about 94 deg horizontal) is the median need at 10 cm depth, and the 90th percentile needs 93 deg. The under-bench option gives nothing with this torso. The pixel width is never a limit. Because every pass count is a reach-proxy upper bound, and the exact-IK sample passes only about half of the calculated passes, the real safe region is smaller than the table shows; before any hardware decision, the exact IK should be run on the full set of calculated passes (see Open items).

## Figures

- Figure 1, calculated passes by depth and gap, for both sides: `20261204_1853_camera_pedestal_study_files/fig1_pass_counts_depth_gap.png`
- Figure 2, lens needed by depth: `20261204_1853_camera_pedestal_study_files/fig2_lens_needed_by_depth.png`
- Figure 3, mount offsets and the share passing: `20261204_1853_camera_pedestal_study_files/fig3_mount_pass_share.png`
- Figure 4, beaker width in pixels by depth: `20261204_1853_camera_pedestal_study_files/fig4_beaker_pixels.png`
- Figure 5, reach proxy, calculated passes and exact IK by pedestal height: `20261204_1853_camera_pedestal_study_files/fig5_reach_ik_by_height.png`

## Caveats and open items

1. **IK is a proxy.** Every pass count uses the reach-map proxy for the arm. The exact-IK sample (172 checks, 3 per layout) passed 92 of them. The true counts are lower. Running exact IK on all 10,219 calculated passes would take about 5 to 6 hours (about 1 to 4 s per check) and is the next step before any hardware decision.
2. **Occlusion is not computed.** Render-based occlusion would tighten the view counts; the instruments would matter there. The 23 recorded occlusion failures are listed in Item 11.
3. **Wrist cameras (Item 8) are not computed.** They need the solved joints at pre-grasp and pre-place.
4. **Reach-map choice.** The grid uses `data/reach_map` (the stance search's maps). The layouts-30 rule d uses `data/reach_map_before_bench`. This choice is still open for David and affects the proxy counts.
5. **Heading spread is ±15 deg only.** The sampler's own spread (sigma 15 deg, `sampler_heading_sigma_deg`) is not sampled as a distribution; three headings are used.
6. **Pedestal grid.** The grid uses 0.02 m steps. The layouts-30 floor and best-height searches use 5 mm steps, so the floor and best height may differ by up to 2 cm.
7. **The 21 unresolved candidates in Item 11** would need the height each recorded check passed at, which the batch did not store.
8. **Layouts without a view-stage stance** (for example depth 50 cm at 30 cm gap and beyond) count as failing in Item 12 and are not in the two-stance counts.

## Files

- Report: `docs/reports/20261204_1853_camera_pedestal_study.md`; figures in `docs/reports/20261204_1853_camera_pedestal_study_files/`.
- Scripts and raw tables (outside the repo): `~/runs/camera_study/` (`study_world.py`, `grid.py`, `fastcheck.py`, `variants.py`, `xcheck.py`, `analyze.py`; tables in `tables/`, per-layout CSVs in `grid/`, `variants/`, `xcheck/`).
- Checks of the method: `verify_fast.py` (fast body and home checks against the originals: 60 of 60 stances identical), `verify_path.py` (path-in does not depend on the layout), `verify_body.py` (the body check does depend on the objects, so it is not cached), `home_test.py` (the removed bodies change nothing for the checked stances), `mount_test.py`, `under_pair.py`.
