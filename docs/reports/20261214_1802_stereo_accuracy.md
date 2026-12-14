# Stereo accuracy vs distance on the eagle camera's lens pair (item 2f)

Date: 2026-12-14, UTC 18:02. Worktree ot-p2f, branch p2f-stereo. Read-only: nothing in src/ or the config changed. Replaces the earlier 17:52 draft (its beaker explanation was wrong; see Caveat 1).

Script: `experiments/stereo_accuracy_study.py` (commits 130d9ed, 6bbb9d0, the pan and beaker-projection commit, and the state-fix commit; see `git log`). Data (git-ignored): `data/stereo_accuracy/default_layout_v4_table.csv` and `data/stereo_accuracy/beaker_opaque_v4_table.csv`. Log: `data/logs/stereo_accuracy_v4_20261214_1800.log`.

## Summary

- **No recorded stereo pairs exist.** The sim renders one lens (`eagle_cam`, the left lens) and no depth image (design plan 14.4). The pairs were rendered for this study from the default layout.
- **Matched hotplate pixels at 0.3 to 0.5 m come close to the bound.** At the 50 mm baseline, BM gives a median disparity error of 0.27 px (bound 0.25 px) and a median depth error of 3.7 mm (bound 3.0 mm). SGBM is looser: 0.38 px and 5.3 mm.
- **Plain surfaces do not match.** The bench top is 77 to 92 % flat. Of its filled pixels, only 35 to 53 % (SGBM) are within 1 px of the true disparity; median depth errors are 3.5 to 8 times the bound.
- **The beaker matches only when it is opaque.** The sim's glass is translucent (alpha 0.35). Its pixels then match the bench behind it: median depth error 23 mm at 0.3 to 0.5 m (bound 3.1 mm). Made opaque, the beaker's median error at 0.3 to 0.5 m is 5.2 mm (bound 3.1 mm).

## Setup

| Item | Value | Source |
|---|---|---|
| Left lens | `eagle_cam`, 640 x 360, vertical fovy 67.67 deg | `EAGLE_RESOLUTION`, `EAGLE_FOVY_DEG` (M460, M158) |
| Focal length f | 268.5 px = (360/2) / tan(fovy/2) | computed |
| Right lens | the left camera moved along its image-right axis by B; same orientation, so the pair is rectified | the study's rendering |
| Baseline B | 50 mm (main); 120 mm (sensitivity) | 50 mm: Gemini 335 overview text, M158. 120 mm: `camera_left_offset_mm` = 60 (M466) read as the lens-midpoint offset. The two disagree; both measured |
| Scene | default layout (`TASK_CFG`), robot at the default stance (the candidate of camera_head_pictures.py) | existing code |
| Views | 15: neck pan -60, -20, 0, +20, +60 deg x tilt 30, 50, 70 deg below level (50 = working pose) | `HEAD_CFG` |
| Matchers | OpenCV StereoSGBM (blockSize 5) and StereoBM (blockSize 15), both 128 disparities, no extra filter | OpenCV, installed |
| Oracle | MuJoCo depth buffer (z along the optical axis) and segmentation by body; never given to the matchers | MuJoCo 3.13.0 |
| Textbook bound | dz = z^2 x 0.25 px / (f x B), with z the median oracle depth of the bin | the brief |
| Flat patch | 7 x 7 grey standard deviation below 2 levels of 255. PROVISIONAL rough cut, used only for the "flat" column | the study |
| Bins | oracle depth 0.3-0.5, 0.5-0.8, 0.8-1.2, 1.2-2.0 m | the brief |

Checks, all passed:
- The free-camera right lens, rendered at the left pose, matches `eagle_cam` exactly (mean absolute pixel difference 0.000, same render settings).
- The depth buffer against the analytic bench-top plane (z 0.962 m), 1.2 million pixels: median 1.2 mm, p90 28 mm. The GL warned that depth accuracy is limited on this VM, so far-range oracle depths carry error of this order.
- The beaker and hotplate sit where the scene puts them: beaker body at (1.00, 0.66, 0.962) m, hotplate at (0.80, 0.66, 0.96) m.

## Results, default layout (the sim as it is), SGBM, 50 mm

"fill" is the share of pixels with a positive disparity. "correct" is the share of filled pixels within 1 px of the true disparity. Depth errors are over filled pixels.

| Body | Bin (m) | n px | fill | flat | disp median (px) | disp p90 (px) | correct | depth median (mm) | depth p90 (mm) | textbook (mm) | z median (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hotplate | 0.3-0.5 | 115,904 | 0.63 | 0.57 | 0.38 | 2.48 | 0.70 | 5.3 | 35.5 | 3.0 | 0.40 |
| hotplate | 0.5-0.8 | 29,581 | 0.99 | 0.55 | 0.79 | 2.33 | 0.60 | 17.9 | 53.7 | 5.3 | 0.53 |
| hotplate | 0.8-2.0 | 0 | - | - | - | - | - | - | - | - | - |
| beaker (translucent) | 0.3-0.5 | 37,451 | 0.72 | 0.00 | 1.63 | 4.13 | 0.40 | 23.3 | 57.6 | 3.1 | 0.41 |
| beaker (translucent) | 0.5-0.8 | 2,423 | 1.00 | 0.01 | 1.59 | 2.75 | 0.36 | 32.2 | 53.5 | 4.9 | 0.51 |
| bench | 0.3-0.5 | 404,484 | 0.41 | 0.85 | 1.68 | 12.78 | 0.42 | 24.5 | 138.5 | 3.6 | 0.44 |
| bench | 0.5-0.8 | 486,868 | 0.46 | 0.90 | 2.27 | 9.37 | 0.35 | 58.0 | 385.7 | 7.1 | 0.62 |
| bench | 0.8-1.2 | 272,339 | 0.59 | 0.92 | 1.08 | 6.61 | 0.48 | 71.8 | 673.3 | 16.8 | 0.95 |
| bench | 1.2-2.0 | 63,147 | 0.78 | 0.77 | 0.83 | 6.34 | 0.53 | 131.3 | 2085.7 | 37.1 | 1.41 |

## Opaque-beaker sensitivity (beaker alpha 1.0 for the whole run; the rest the same)

| Body | Bin (m) | n px | fill | flat | disp median (px) | disp p90 (px) | correct | depth median (mm) | depth p90 (mm) | textbook (mm) | z median (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| beaker (opaque) | 0.3-0.5 | 37,451 | 0.72 | 0.07 | 0.39 | 2.47 | 0.76 | 5.2 | 35.8 | 3.1 | 0.41 |
| beaker (opaque) | 0.5-0.8 | 2,423 | 0.98 | 0.08 | 0.85 | 2.73 | 0.58 | 16.9 | 53.0 | 4.9 | 0.51 |

The other bodies move by at most a few percent (the opaque beaker hides some bench). Full tables: the two CSVs.

## Matcher and baseline comparison (hotplate, beaker, bench, 0.3 to 0.8 m)

| Matcher, baseline | Body | Bin (m) | fill | disp median (px) | correct | depth median (mm) | depth p90 (mm) | textbook (mm) |
|---|---|---|---|---|---|---|---|---|
| BM, 50 mm | hotplate | 0.3-0.5 | 0.45 | 0.27 | 0.89 | 3.7 | 15.4 | 3.0 |
| BM, 50 mm | hotplate | 0.5-0.8 | 0.71 | 0.37 | 0.88 | 8.0 | 24.2 | 5.3 |
| BM, 50 mm | beaker (opaque) | 0.3-0.5 | 0.41 | 0.59 | 0.61 | 8.6 | 42.2 | 3.1 |
| SGBM, 120 mm | hotplate | 0.3-0.5 | 0.55 | 0.53 | 0.61 | 3.1 | 29.6 | 1.3 |
| BM, 120 mm | hotplate | 0.3-0.5 | 0.35 | 0.59 | 0.67 | 3.4 | 15.3 | 1.3 |
| SGBM, 120 mm | beaker (opaque) | 0.3-0.5 | 0.63 | 1.66 | 0.39 | 10.2 | 26.2 | 1.3 |
| BM, 120 mm | beaker (opaque) | 0.3-0.5 | 0.18 | 1.61 | 0.35 | 9.7 | 45.1 | 1.3 |
| SGBM, 120 mm | bench | 0.3-0.5 | 0.34 | 3.24 | 0.31 | 20.4 | 144.0 | 1.5 |
| BM, 120 mm | bench | 0.3-0.5 | 0.17 | 1.37 | 0.42 | 8.6 | 146.7 | 1.5 |
| BM, 50 mm | bench | 0.3-0.5 | 0.28 | 1.24 | 0.46 | 18.7 | 235.3 | 3.6 |

## Reading the numbers

- **Textured, close surfaces match the bound with BM at 50 mm.** The hotplate at 0.3 to 0.5 m has a median disparity error of 0.27 px against a 0.25 px bound. SGBM at the same baseline is about 1.4 times looser on the same pixels.
- **The 120 mm baseline helps less than the bound suggests.** The bound is 2.4 times tighter. For the hotplate at 0.3 to 0.5 m the median depth error falls only from 3.7 to 5.3 mm (50 mm) to 3.1 to 3.4 mm (120 mm), against bounds of 3.0 and 1.3 mm, because the median disparity error grows to 0.5 to 0.6 px. For the opaque beaker it gets worse (median disparity 1.6 px). The matchers (block size, 128-disparity range, no sub-pixel refinement) limit this, more than the geometry does.
- **Plain surfaces dominate the error.** The bench top is 77 to 92 % flat. Where a bench pixel is filled, it is often a false match, so its fill rate is not an accuracy measure. The bench's depth errors (24 to 131 mm median) are 3.5 to 8 times the bound at 50 mm.
- **Beyond about 0.8 m there is only bench.** The 1.2 to 2.0 m row is bench only and is not a usable accuracy figure. The bench is flat there, and the oracle's far-range error (p90 28 mm) is of the same order as the bound (37 mm).
- **The hotplate is in view only at 0.3 to 0.8 m** in these 15 views.

## Caveats

1. **Beaker placement (fixed in this run).** The first runs (17:52 draft and the logs `stereo_accuracy_20261214_1551.log`, `..._1638.log`, `..._v3_...log`) built the stance data from the XML's default state, which left the beaker, a free body, at the origin under the bench. They had zero beaker pixels, and the opacity test did not change that. Since then the study starts from the simulator's state (`StanceChecks(m, sim.data, ...)`), and the beaker is at its task pose. The camera_head_pictures.py code has the same start (`StanceChecks(m, None, ...)`), so its pictures would also lack the beaker; that is noted for whoever uses those pictures, not changed here.
2. **Translucent glass.** The sim's beaker is translucent (alpha 0.35, `BEAKER_CFG` rgba). Its matched pixels are the bench seen through the glass, so the translucent row above is not a beaker measurement. The opaque row is a sensitivity stand-in.
3. **Baseline.** 50 mm (M158) and 120 mm (M466's 60 mm offset read as the lens midpoint) are both measured. The choice is David's (Needs a decision).
4. **Sensor resolution and focal length.** The stand-in uses the colour geometry (640 x 360, f = 268.5 px). M158 lists the depth sensor at up to 1280 x 800 with a 90 x 65 degree depth field. At 1280 px and 90 degrees horizontal, f would be 640 px, so each textbook bound here would be 2.4 times smaller at the same baseline. The matching would also change at that resolution; it was not measured.
5. **Textures.** The sim's surfaces are flat colours with no pattern. The repo's spec text calls the Gemini 305 passive stereo (design plan 14.3). If the real unit projects an infrared pattern (not in the repo's excerpts; not checked), real bench-top matching would be far better than the numbers here.
6. **Clean images.** No sensor noise, lens distortion, exposure change, or shadows (the eagle rig renders without shadows). The numbers are optimistic for noise and pessimistic for texture.
7. **Matchers.** Stock OpenCV settings, one parameter set (block 5 SGBM, block 15 BM, 128 disparities), no left-right check, no sub-pixel refinement beyond OpenCV's own. Other settings could tighten the bench numbers; they would not change the flat-surface conclusion.
8. **Views.** One stance on the default layout, 15 neck poses. The hotplate and beaker occupy only 0.3 to 0.8 m in these views.

## Needs a decision (David)

- **Eagle stereo baseline:** (a) 50 mm, per M158; (b) 120 mm, if M466's 60 mm offset is the lens midpoint; (c) a value from the hardware team.
- **Should the sim render a stereo pair and a depth image at all?** Currently neither. If yes: the depth sensor's resolution and field of view (M158's 90 x 65 degrees vs the colour stand-in), and whether it projects an infrared pattern (the largest effect on bench-top numbers).
- **The beaker in a depth or stereo model:** keep the translucent glass (no matchable surface), or make the depth surface opaque.
- **camera_head_pictures.py and any other `StanceChecks(m, None, ...)` user** start with the beaker at the origin. Fix by passing the simulator's data? (Outside this item; not changed.)

## Commits

See `git log --oneline -8` on branch p2f-stereo: the study script commits, the state-fix commit, the progress note and this report.
