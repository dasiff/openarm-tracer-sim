# Stereo accuracy vs distance on the eagle camera's lens pair (item 2f)

Date: 2026-12-14 (UTC 17:52). Worktree ot-p2f, branch p2f-stereo. Read-only: nothing in src/ or the config changed.
Script: `experiments/stereo_accuracy_study.py` (commits 130d9ed, 6bbb9d0). Data: `data/stereo_accuracy/*_table.csv` (git-ignored). Logs: `data/logs/stereo_accuracy_20261214_1551.log` (default layout), `data/logs/stereo_accuracy_20261214_1638.log` (opaque-beaker run, see below).

## Summary

- **No recorded stereo pairs exist.** The sim renders one lens (the `eagle_cam`, the left lens) and no depth image (design plan 14.4). The brief's search for `ir_left` / `stereo` / baseline found only the spec values in `src/robot_specs.py` (`HEAD_CFG`, `EAGLE_*`) and the M158 and M466 rows. So the pairs were rendered for this study.
- **Matched hotplate pixels at 0.3 to 0.5 m are at the textbook bound.** With the 50 mm baseline, SGBM gives a median disparity error of 0.27 px (bound 0.25 px) and a median depth error of 4.0 mm (bound 3.7 mm).
- **The bench top fails.** 78 to 92 % of its 7 x 7 patches have no texture, so only 35 to 55 % of the filled bench pixels are within 1 px of the true disparity. Median depth errors are 46 to 57 mm at 0.3 to 1.2 m, 3 to 14 times the bound.
- **The beaker has no pixels in this scene** (see Caveats 1).

## Setup

| Item | Value | Source |
|---|---|---|
| Left lens | `eagle_cam`, 640 x 360, vertical fovy 67.67 deg | `EAGLE_RESOLUTION`, `EAGLE_FOVY_DEG` (M460, M158) |
| Focal length | 268.5 px, from (360/2) / tan(fovy/2) | computed |
| Right lens | the left camera moved along its image-right axis by B; same orientation, so the pair is rectified | the study's own rendering |
| Baseline B | 50 mm (main); 120 mm (sensitivity) | 50 mm: Gemini 335 overview text, M158. 120 mm: `camera_left_offset_mm` = 60 (M466) read as the lens midpoint offset. The two disagree; both measured |
| Scene | default layout (`TASK_CFG`), robot at the default stance (camera_head_pictures.py candidate) | existing code |
| Views | 9: neck pan -20, 0, +20 deg x tilt 30, 50, 70 deg below level (50 = working pose) | `HEAD_CFG` |
| Matchers | OpenCV StereoSGBM (blockSize 5, 128 disparities) and StereoBM (blockSize 15, 128 disparities); no extra filter | OpenCV, installed |
| Oracle | MuJoCo depth buffer (z along the optical axis) and segmentation by body; never used by the matchers | MuJoCo 3.13.0 |
| Textbook bound | dz = z^2 x 0.25 px / (f x B), with z the median oracle depth of the bin | the brief |
| Flat patch | 7 x 7 grey std below 2 levels (of 255). PROVISIONAL rough cut, used only for the flat column | the study |

Checks: the free-camera right lens rendered at the left pose matches `eagle_cam` exactly (mean abs pixel difference 0.000, same render settings). The depth buffer on bench-top pixels against the analytic plane (z 0.96 m): median 1.05 mm, p90 18.7 mm.

## Results: default layout, SGBM, 50 mm (main)

Bins are the oracle depth of each pixel. "fill" is the share of pixels with a positive disparity. "correct" is the share of filled pixels within 1 px of the true disparity. Depth errors are over filled pixels.

| Body | Bin (m) | n px | fill | flat | disp median (px) | disp p90 (px) | correct | depth median (mm) | depth p90 (mm) | textbook (mm) |
|---|---|---|---|---|---|---|---|---|---|---|
| hotplate | 0.3-0.5 | 43120 | 0.97 | 0.46 | **0.27** | 1.88 | 0.81 | **4.0** | 28.2 | 3.7 |
| hotplate | 0.5-0.8 | 29190 | 0.99 | 0.56 | 0.81 | 2.33 | 0.59 | 18.1 | 54.1 | 5.3 |
| hotplate | 0.8-2.0 | 0 | - | - | - | - | - | - | - | - |
| bench | 0.3-0.5 | 321403 | 0.37 | 0.88 | 3.49 | 13.2 | 0.35 | 52.0 | 143.9 | 3.6 |
| bench | 0.5-0.8 | 349392 | 0.48 | 0.91 | 1.72 | 8.38 | 0.40 | 46.0 | 337.1 | 6.7 |
| bench | 0.8-1.2 | 180641 | 0.61 | 0.92 | 0.85 | 4.60 | 0.55 | 56.8 | 371.0 | 16.9 |
| bench | 1.2-2.0 | 43952 | 0.80 | 0.78 | 0.78 | 6.36 | 0.55 | 116.3 | 2125 | 37.1 |
| beaker | all bins | 0 | - | - | - | - | - | - | - | - |

## Results: StereoBM and the 120 mm baseline (hotplate and bench, 0.3 to 0.8 m)

| Matcher, baseline | Body | Bin (m) | fill | disp median (px) | correct | depth median (mm) | depth p90 (mm) | textbook (mm) |
|---|---|---|---|---|---|---|---|---|
| BM, 50 mm | hotplate | 0.3-0.5 | 0.76 | 0.24 | 0.91 | 3.6 | 14.8 | 3.7 |
| BM, 50 mm | hotplate | 0.5-0.8 | 0.71 | 0.37 | 0.88 | 8.0 | 24.2 | 5.3 |
| BM, 50 mm | bench | 0.3-0.5 | 0.26 | 7.03 | 0.36 | 98.9 | 294.7 | 3.6 |
| SGBM, 120 mm | hotplate | 0.3-0.5 | 0.88 | 0.36 | 0.72 | 2.2 | 21.6 | 1.5 |
| SGBM, 120 mm | hotplate | 0.5-0.8 | 0.82 | 1.33 | 0.43 | 12.5 | 62.4 | 2.2 |
| BM, 120 mm | hotplate | 0.3-0.5 | 0.62 | 0.53 | 0.71 | 3.3 | 16.2 | 1.5 |
| BM, 120 mm | hotplate | 0.5-0.8 | 0.52 | 1.14 | 0.46 | 10.1 | 26.6 | 2.2 |
| SGBM, 120 mm | bench | 0.3-0.5 | 0.31 | 9.06 | 0.27 | 58.1 | 148.7 | 1.5 |
| BM, 120 mm | bench | 0.3-0.5 | 0.16 | 2.05 | 0.35 | 13.2 | 158.2 | 1.5 |

Full table (all bins, both matchers, both baselines, and the "all" rows): `data/stereo_accuracy/default_layout_v2_table.csv`.

## Reading the numbers

- **Textured surfaces at close range match the bound.** The hotplate at 0.3 to 0.5 m reaches the bound with both matchers (50 mm). At 120 mm the bound is 2.4 times tighter (1.5 mm) and SGBM stays near it (2.2 mm median).
- **Plain surfaces do not match.** The bench top is 88 to 92 % flat. Where a filled pixel is wrong, its depth error is tens of millimetres, not millimetres. The fill rate on the bench is not a measure of accuracy: a filled pixel is often a false match.
- **Beyond about 0.8 m the study has little object data.** Only bench pixels are in view at 0.8 to 2 m, and the bench is flat. The 1.2 to 2 m depth errors (116 mm median, SGBM) are therefore not a usable accuracy figure. The textbook bound there is 37 mm (50 mm baseline) and 15 mm (120 mm).
- **Oracle limit.** The MuJoCo depth buffer has limited precision on this software GL (warning in the log: ARB_clip_control unavailable). Its p90 error against the bench-top plane is 18.7 mm, which is about half the 1.2 to 2 m bound. Errors in the far bins are partly the oracle's.

## Caveats

1. **Beaker.** The simulated glass is translucent (alpha 0.35, `BEAKER_CFG` rgba). The segmentation pass gives the beaker zero pixels in all nine views (its body is `task_beaker`; the translucent geoms appear to be left out of that pass; not confirmed). The beaker sensitivity run sets its alpha to 1.0 for the whole run; its result is in the section below if it finished.
2. **Baseline.** 50 mm (M158) and 120 mm (M466's 60 mm offset read as a midpoint offset) are both measured. Which one the sim should use is David's choice (Needs a decision).
3. **Sensor resolution and focal length.** The stand-in uses the colour geometry (640 x 360, 268.5 px). M158 lists the depth sensor at up to 1280 x 800 with a 90 x 65 degree depth field. At 1280 px and 90 degrees horizontal, f would be 640 px, so every textbook bound here would be 2.4 times smaller at the same baseline. The matching numbers would change with resolution too; they were not measured at that resolution.
4. **Textures.** The sim's surfaces are flat colours with no pattern. The repo's spec text says the Gemini 305 is passive stereo (design plan 14.3). If the real unit projects an infrared pattern (not in the repo's excerpts; not checked), real bench-top matching would be far better than the numbers here.
5. **Clean images.** No sensor noise, no lens distortion, no exposure change, no shadows (as the eagle rig renders). The numbers are optimistic for noise and pessimistic for texture.
6. **Views.** One stance and nine neck poses, on the default layout. Hotplate pixels exist only at 0.3 to 0.8 m in these views.
7. **Superseded run.** The first run (log `stereo_accuracy_20261214_1533.log`) had the same geometry but no disparity-error column, no flat share, no bench-top oracle check, and a free-camera mismatch (mean 3.4 grey levels against `eagle_cam`), which went to 0.000 once the shadow flags were set on both renderers. Its numbers are not used.

## Needs a decision (David)

- **Eagle stereo baseline:** (a) 50 mm, as M158 says for the Gemini 335 overview; (b) 120 mm, if M466's 60 mm offset means the lens midpoint; (c) a different value from the hardware team.
- **Should the sim render a stereo pair and a depth image at all?** Currently it does neither. If yes: which depth resolution and field of view (M158 depth 90 x 65 degrees vs the colour stand-in), and whether the depth sensor projects a pattern (a model choice that changes the bench numbers most).
- **Translucent beaker in a depth or stereo model:** leave the glass translucent (no depth or match surface), or make the depth surface opaque.

## Commits

- `130d9ed` study script (first version)
- `6bbb9d0` study script: disparity error, flat share, bench-top check, beaker option
- this report and the progress note (see `git log`)
