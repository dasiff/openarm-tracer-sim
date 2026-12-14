# Locator uncertainty: is the reported sigma honest? (item 2b, Dec 14 run)

Branch `p2b-locator-sigma` (from main 0132800, which has item 2a). Decided by David 2026-12-14: the reported sigma of the perception locator must be honest. Rows M710 (box-centre bias term, coefficient PROVISIONAL), M711 (the 2-D form, PROVISIONAL), M712 (the bias in the steady-offset floor, PROVISIONAL). Perception stays OFF by default; no sim-truth path changes.

## 1. What was measured

Script: `experiments/locator_uncertainty_study.py` (kinematic views, as the 2a check and the bias diagnosis; the stand-in's own `CameraFrames.capture`, the detector with its noise on, and `PerceptionSource._sighting`). Views: base at 0.3, 0.5, 0.8, 1.2, 1.8 m from the beaker; beaker at bearing -30, 0, +30 deg; pedestal 0.05, 0.25, 0.41 m (camera height); head tilt aimed at the beaker's mid-height with offsets -8, 0, +8 deg. 135 views, 20 detector draws each (each draw a new detector, so a new steady offset and wobble). 2,327 detections; 373 missed (no detection); 135 noise-off sightings (exact box).

Grazing angles reached: 10.9 to 71.5 deg. Ranges: 0.3 to 1.9 m.

Truth: the `beaker_base` site. Error split along the line of sight (camera to beaker, horizontal) and across it.

Two coverage tests, both at the 2.45 sd line (95 % of a 2-D Gaussian):
- **iso**: the reported 1-D sigma taken as the sd in both horizontal directions (the fusion's form today).
- **2-D**: sd along the line of sight = sigma; sd across = sigma x sin(grazing angle) (a horizontal pixel error moves the hit across the line of sight by R sigma_px / f; a vertical one moves it along by R sigma_px / (f sin alpha)).

## 2. Results

Before = the pre-change formula (pixel part only); after = with the box-centre bias term (coefficient 0.25). Both come from the same run on the same sightings (the position does not depend on the term; the "before" sigma is the same code with the coefficient 0, which the locator test checks).

### 2.1 Whole study

| | sigma median (cm) | |error|/sigma median | iso coverage | 2-D coverage |
|---|---|---|---|---|
| before | 1.93 | 0.93 | 95.2 % | 93.3 % |
| after (0.25) | 2.46 | 0.75 | 98.2 % | 95.7 % |

### 2.2 By distance (range from the camera to the traced point)

| range | n | sigma before / after (cm) | 2-D before | 2-D after | iso after | bias along / across after (cm) |
|---|---|---|---|---|---|---|
| 0.0 to 0.6 m | 490 | 1.37 / 2.49 | 92.2 % | 96.5 % | 100 % | +0.22 / -0.31 |
| 0.6 to 1.0 m | 942 | 1.46 / 1.91 | 90.8 % | 94.1 % | 96.4 % | +0.30 / -0.23 |
| 1.0 to 1.5 m | 662 | 2.55 / 2.63 | 96.5 % | 97.1 % | 99.4 % | +0.07 / -0.09 |
| 1.5 m and more | 233 | 4.10 / 4.12 | 97.0 % | 97.0 % | 98.3 % | -0.22 / 0.00 |

### 2.3 By grazing angle (ray to the traced plane)

| grazing | n | sigma before / after (cm) | 2-D before | 2-D after | iso after | bias along / across after (cm) |
|---|---|---|---|---|---|---|
| 0 to 15 deg | 83 | 5.98 / 6.00 | 97.6 % | 97.6 % | 98.8 % | -0.15 / +0.07 |
| 15 to 25 deg | 545 | 3.39 / 3.48 | 97.2 % | 97.4 % | 99.3 % | +0.39 / -0.08 |
| 25 to 40 deg | 648 | 2.23 / 2.47 | 97.1 % | 98.0 % | 99.4 % | -0.24 / -0.05 |
| 40 to 91 deg | 1,051 | 1.24 / 1.87 | 88.7 % | 93.3 % | 96.9 % | +0.33 / -0.34 |

### 2.4 Cells (range x grazing), 2-D coverage before / after (n)

| range \ grazing | 0 to 15 | 15 to 25 | 25 to 40 | 40 to 91 |
|---|---|---|---|---|
| 0.0 to 0.6 m | - | - | 96.6 / 98.0 (149) | 90.3 / 95.9 (341) |
| 0.6 to 1.0 m | - | 99.3 / 99.3 (141) | 97.6 / 98.4 (246) | **85.6 / 90.8** (555) |
| 1.0 to 1.5 m | - | 96.5 / 96.9 (254) | 96.8 / 97.6 (253) | 96.1 / 96.8 (155) |
| 1.5 m and more | 97.6 / 97.6 (83) | 96.7 / 96.7 (150) | - | - |

Bold: the only cell that stays under 95 % after the change. Its under-coverage is occlusion (section 3.3).

### 2.5 Coefficient sweep (same sightings, offline)

| coefficient | 2-D coverage, all | worst cell, 2-D |
|---|---|---|
| 0 (pixel only, today) | 93.3 % | 85.6 % |
| 0.10 | 94.2 % | 87.0 % |
| **0.25 (chosen, PROVISIONAL)** | **95.7 %** | **90.8 %** |
| 0.40 | 96.6 % | 93.2 % |

Without the 11 occluded views (section 3.3): 2-D coverage 95.9 % before, 97.7 % after (0.25); the weak cell (0.6 to 1.0 m, 40 to 91 deg) 93.0 % before, 97.0 % after.

## 3. Findings

### 3.1 The pixel error alone is nearly calibrated, and the 1-D sigma is conservative across

The pixel part of the sigma reproduces the error in a noise-only cylinder model (pure numpy, beaker radius and height, eagle camera 640 x 360 at 67.67 deg): 2-D coverage 86 to 96 %, iso 90 to 98 %. The 1-D sigma (along the line of sight) is correct along and conservative across: the across sd is sin(alpha) of the along sd, so at 10 to 25 deg grazing the one-number form overstates the across sd by a factor of about 2.4 to 5.8 (1 / sin alpha). That is safe for the test, but the fusion gets less out of an across sighting than it could.

### 3.2 The box centre is pulled along the line of sight (the 2a residual, scaled by the beaker's radius)

The noise-off box centre of a beaker-sized cylinder projects below or above the axis midpoint by an amount that depends on the rims' perspective. The locator then puts the hit point along the line of sight by a pull of 0.23 x r / R at 10 deg grazing (r = 0.035 m; it falls with range as 1/R at every angle), 0.13 x r / R at 15 deg, 0.08 x r / R at 20 deg, and changes sign near 35 deg (table in `perception_locator_test.py`). The sim's noise-off errors agree: bias along the line of sight -0.2 to +0.4 cm on the clean views (section 2.2, bias columns). The pull is not in the sigma before the change, and it is the largest where the sigma is smallest (near, shallow). That is the cell structure of the "before" table.

The bias term (M710): sigma_along = sqrt(pixel_along^2 + (0.25 x r / R)^2). At 0.25, the cylinder model's largest pull (0.234 at 10 deg) is inside the bound at every tested view (largest pull / bound = 0.94, locator test).

### 3.3 Occlusion is the remaining gap (not in the 2b list)

Eleven of the 135 views, all with the arms in front of the beaker (pedestal 0.25 or 0.41 m, base 0.3 or 0.5 m away), have a box of less than 60 % of its expected area. In those views the box is cut short, and the box centre moves by up to 5 cm (for example 5.2 cm along the line of sight at 0.5 m, 55 deg, pedestal 0.41 m: the box is 158 px, against 1,200 to 2,700 px in open views at 0.5 m). These 187 detections (8 % of the sightings) have a 2-D coverage of 73 % after the change, and they are the whole of the "worst cell" result. The formula has no visibility term: the locator does not know how much of the beaker is hidden. Building one needs the detection's box size inside `locate()` (an interface change): see "Needs a decision".

### 3.4 Steep, near views are over-conservative with a constant coefficient

At 40 to 91 deg and under 0.6 m, the sigma doubles (1.19 to 2.48 cm median) while the median error is 1.2 sd before and 0.7 sd after. The cylinder model's pull at steep views is only 0.02 to 0.06 x r / R, so the constant 0.25 is far above the model there; it is also what covers the occluded views in the same cells. An angle-dependent bound (the model's value per angle, not a constant) was checked offline on the same sightings: it gives 93.6 % 2-D overall and 91.2 % in the near-steep cell, i.e. it does not reach 95 % because the occlusion is not in it. The constant is kept (simple, covers the sim); the angle table is on the later list.

### 3.5 Is a 2-D form needed? (PROVISIONAL answer: keep one number for the fusion, test both ways)

- The 2-D test is stricter than iso by 2 to 3 points overall (93.3 vs 95.2 before; 95.7 vs 98.2 after). The iso test is conservative across; the 2-D test uses the across sd and is the calibrated one.
- The fusion needs one number per sighting to keep its interface. Using the across precision would need the 2-D covariance in the fusion (a larger change; a decision for David).
- Decision (M711, PROVISIONAL): the sigma stays one number (along the line of sight, bias included). The across sd is implied (pixel part times sin alpha). The 2-D covariance in the fusion is open.

### 3.6 The bias also goes in the floor (M712, PROVISIONAL)

The fusion's floor (M479) is the part of the sigma that does not average down with more viewpoints. The bias is a systematic pull that is redrawn with the viewpoint, so it sits in the floor with the steady offset: floor = sqrt(offset part^2 + bias^2), then divided by sqrt(number of viewpoints) as before.

## 4. The change (code)

| file | change |
|---|---|
| `src/perception/locator.py` | `locate(..., object_radius_m=0.0, bias_coef=0.0)`: sigma_along = sqrt(pixel^2 + (coef x radius / R)^2); `known_radius(kind)` (beaker 0.035 m; boxes and unknown kinds 0); module docstring states the 2-D form. Zero radius or zero coefficient gives the pixel-only sigma exactly. |
| `src/perception/source.py` | `_sighting`: passes the radius and `PERCEPTION_CFG["box_bias_coef"]` to both plane tries and to the floor. |
| `src/task_config.py` | `PERCEPTION_CFG["box_bias_coef"] = 0.25` (PROVISIONAL, row M710). |
| `experiments/perception_locator_test.py` | new checks only (no existing check edited): known_radius; zero radius and zero coefficient give the old sigma; the bias adds in quadrature (exact at 2 m); the hit point is unchanged; cylinder model: the box-centre pull is inside the bound in all 35 views (10 to 75 deg, 0.3 to 1.8 m). The table is printed. |
| `experiments/locator_uncertainty_study.py` | new: the views, the study, the before/after columns from one run, the coefficient sweep; `--from-csv` recomputes the summary from a saved samples file. |
| `experiments/locator_ghost_run.py` | new: a pipeline `--perception` run cut at a sim time (passive source; `run_loop` ends the loop). |
| `docs/mpvi_decisions.md` | rows M710, M711, M712. |
| `docs/design_plan.md` | sections 18.3 and 18.4 (status markers and the honest-sigma paragraph). |

Tests: `perception_locator_test.py` exit 0 (all old and new checks); `perception_detector_test.py`, `perception_fusion_test.py`, `perception_camera_log_test.py`, `perception_no_peek_test.py`, `perception_shared_source_test.py`, `perception_switch_test.py` exit 0. No existing check encodes the old formula with the bias term active: the existing locator checks call `locate` without a radius, so they keep the pixel-only sigma by design.

## 5. Pre-drive ghost (seeds 1 to 3)

Runs: `experiments/locator_ghost_run.py --seed S --until-s 60` with `--perception` on, the real pipeline cut at 60 s of sim time. "After" is this branch; "before" is the snapshot of the pre-change code (src as of 39229ae). Logs `data/logs/ghost_{before,after}_seedS_*.log`, outputs `data/ghost/{before,after}_seedS/`. The runs share the 6 GB budget with other jobs and run one at a time, so only some are done at the time of writing (table).

| run | status | ghost estimate at t = 1.4 s | error | sigma before, after (cm) | ghost leaves |
|---|---|---|---|---|---|
| seed 1, after | done, exit 0, peak RSS 4.4 GB | (0.051, 4.173) m | 3.64 m | 1.98 (derived), 2.11 | tentative until t = 34.8 s, then the real beaker (moved) |
| seed 2, after | done, exit 0 | (0.428, 4.579) m | 3.96 m | 1.98 (derived), 2.11 | tentative until t = 43.2 s, then the real beaker (moved) |
| seed 3, after | queued | | | | |
| seeds 1 to 3, before | queued | | | | |

The "before" sigma above is derived, not measured: the change moves only the sigma (the hit point is unchanged, tested in `perception_locator_test.py`), so before = sqrt(after² − bias²) with bias = 0.25 x 0.035 / t and t = 1.24 m (the ghost's range from the believed camera). The queued before runs will confirm it.

What the numbers say:

1. **The ghost does not disappear, and it does not carry honest large uncertainty.** Its reported sigma is 2.1 cm both ways. The error is 3.6 to 4.0 m, which no pixel sigma of 2 cm can cover. The bias term moves sigma by 0.1 cm. The honest sigma is honest about the pixel noise of a sighting; it cannot represent a sighting that is not of the beaker.
2. **It stays tentative.** Only a confirmed beaker is written to the world model (M483), so the ghost was not used by the planner in these seeds. The real beaker replaced it when it was seen (seed 1 at 34.8 s, seed 2 at 43.2 s), and the estimate then converged to the oracle (within 1 cm from t = 40.6 s in seed 1 and t = 48.4 s in seed 2).
3. **The camera pose is not the cause.** The believed camera is 15 cm (seed 1) and 22 cm (seed 2) from the true one (the oracle columns), and the forward vectors agree to about 1 degree (seed 1).
4. **The beaker is not in view.** At t = 1.4 s the true beaker centre is 2.9 m from the true camera, 115 degrees off its optical axis (behind it). So the beaker-labelled box in that frame is not a view of the beaker. The ghost lies 1.2 to 1.4 m in front of the camera in both seeds, at about the same image position, so this is a stable image feature, not random error.
5. **The cause is not isolated.** The box comes from the segmentation of the camera frames (`src/perception/camera_frames.py`, `boxes_from_segmentation` with the beaker body's geoms). A static probe with the model's default pose (`load_task`) finds no geometry on the ray from the true camera toward the ghost point, and the robot's posture at t = 1.4 s is not reproduced there, so the probe does not settle it. The next step is a dump of the first frame's segmentation in one run (the state at t = 1.4 s is needed).

Consequence for the question in the brief: the ghost is a wrong-object sighting at the first frame, which the locator's sigma cannot express. Correcting the sigma does not remove it, and it does not make it honest either. It is held back only by the tentative status. See section 6, item 5.

## 6. Needs a decision (David)

1. **Occlusion (section 3.3).** Options: (a) a visibility term: the expected box area from the beaker's size and range (f x h / R, r) against the box in the image, and a bias bound from the hidden part; needs the box size in `locate()` (interface); (b) gate: drop a detection whose box is under about 60 % of its expected area (source change; the robot sees less); (c) leave it, and report the coverage of occluded detections as a known limit. Numbers: 8 % of sightings, 11 of 135 views, all with the arms in front.
2. **2-D covariance in the fusion (M711).** Options: (a) keep one number (today; conservative across by 2.5 to 6 at 10 to 25 deg); (b) the fusion takes the along and across sd (interface change in `PerceptionFusion`).
3. **Angle-dependent bias bound (section 3.4).** Options: (a) the constant 0.25 (built; over-conservative at steep near views, sigma doubles there); (b) the model's value per angle (a table in config; coverage 93.6 %, below 95 % without the occlusion term).
4. **The coefficient 0.25 (M710).** The value is the model's largest pull at 10 deg, rounded up. It needs David's review; the sim sightings show 0.25 gives 95.7 % (2-D) overall.
5. **The ghost (section 5).** The sigma fix does not remove it (2.1 cm before and after; the error is 3.6 to 4.0 m). Options: (a) first find its source: dump the first frame's segmentation for seed 1 (one run, state at t = 1.4 s) and check which geom gives the beaker label; this is a detector or render question, not a sigma question, and I recommend it first; (b) a plausibility gate in the source: refuse a sighting whose estimate lies far outside the room's known bench area (the robot knows the bench from the lab map; a beaker cannot be 1.2 m in front of the camera on open floor, unless the map says there is a bench there); (c) leave it: the ghost stays tentative and the planner uses confirmed objects only (M483), so it did not affect the pick in seeds 1 and 2. Also needed: whether a tentative ghost should be shown in the logs as "tentative with a 3.6 m error" (it is honest only in the sense that it is tentative).

## 7. Not done and limits

- Kinematic views only: the believed camera is the true one (no localizer error, encoder rounding only), no arm motion, no physics. The noise model is the stand-in's; the real detector's error is unknown.
- The coverage uses the beaker only (the chain detects beakers only).
- The sim views reach 10.9 to 71.5 deg; the cylinder model is checked at 10 to 75 deg. Below about 10 deg the model's pull grows past the bound at ranges of 0.8 m and more (0.52 x r / R at 5 deg and 0.8 m). The study's views did not go below 10.9 deg; a view that shallow needs a range of about 2 m or more at this camera height, and none was run.
- The pipeline ghost runs are cut at 60 s of sim time (the pre-drive and the first drive), not full episodes.

## 8. Runs and files

- Study, before and after (one run): `data/locator_uncertainty/samples_after.csv`, `bins_after.json` (git-ignored); log `data/logs/locator_uncertainty_after_20261214.log`. The first attempt (before) crashed on a noise-off row (a divide by zero in the study, not in src) and was rerun as the combined study.
- Summary recomputed from the samples with `--from-csv` after a variable-order bug in the summary was fixed (no second simulator run).
- Ghost runs (section 5): `data/ghost/after_seed1`, `data/ghost/after_seed2` (done); `data/ghost/after_seed3` and the three `data/ghost/before_seed*` folders are queued in tmux `p2b_ghost_after` and `p2b_ghost_before` (logs `data/logs/ghost_*_chain.out`). When they finish, the derived before sigma in section 5 should be checked against `beaker_sigma_m` in `data/ghost/before_seed1/perception_log.csv`.
- Scratch probes (not in the repo): `/home/vboxuser/scratch/p2b/ghost_probe.py` (ray cast from the logged true camera toward the ghost point, default model pose: no geometry hit), `ghost_probe2.py` (beaker model-default position: origin, not in front of the camera).
