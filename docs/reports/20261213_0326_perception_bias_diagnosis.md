# Perception stand-in: where the beaker bias comes from (read-only diagnosis)

Date: 2026-12-13, 03:26 (VM clock). Branch `perception-bias-diagnosis`, made from `perception-standin` (cd63ed3). Read-only: no change to `src/`, no config value changed, nothing fixed.
Script: `experiments/perception_bias_diagnosis.py`. Run log: `data/logs/perception_bias_diagnosis_20261213_0340.log` (exit 0). Per-view, per-draw and sensitivity tables: `data/perception_bias_diagnosis/` (git-ignored; written by the script).
Context: `docs/reports/20261211_2038_perception_standin_episode.md` and its addendum (ON seed 1: median error 2.4 cm, reported sigma 1.3 to 1.6 cm).

## 1. Summary (plain language)

- **The bias comes from the locator's choice of image point.** The stand-in takes the centre of the beaker's bounding box in the image and sends a ray through it to the bench plane. That image point lies at the height of the beaker's mid-height on its axis (51 to 58 mm above the base, for a 100 mm beaker, when the beaker is mostly visible). A ray through that point lands on the bench beyond the beaker base, away from the camera, by about z x cot(alpha), where alpha is the ray's angle below horizontal. Across the 12 views this gives 3.9 to 7.4 cm.
- **This is the whole of the noise-free error.** With the noise switched off (a zeroed copy of the error model, same views), the error stays: 4.71 cm for the seed-1 handoff view, 5.84 cm for seed 2, 3.94 cm for seed 3. The centre-ray term alone explains 4.65 of the 4.71 cm for seed 1. So the error comes from the pipeline, not from the error model.
- **It is along the line of sight, not sideways.** Along-ray (away from the camera) error is 3.9 to 7.4 cm; sideways error is at most 0.7 cm. The sideways part is small because the camera pose is accurate (position error 0.03 mm, angle 0.04 degrees).
- **Things that do not cause it:** the camera pose the locator uses (encoder rounding adds 0.04 to 0.09 cm); the bench height (the assumed 0.960 m is the true top; the settled beaker sinks 0.19 mm, giving 0.015 cm); the error model (the bias is the same with noise off). The localizer's base error at handoff (2.2 to 4.2 mm along and 4 to 7 mm lateral across the three seeds, sign not confirmed) moves the estimate by up to 0.5 cm.
- **Occlusion matters only when most of the beaker is hidden.** Only one view had under 50% visible (47%): its box centre moved up to 72 mm and the error rose by about 1.3 cm. Views at 72% and above showed no change.
- **Noise does not create the bias.** The stand-in's steady offset, wobble and misses are zero-mean. In each view they add a spread of 1.5 to 2.3 cm (sd). The median of the 20 draws lies 0 to 0.7 cm below the noise-free error, which is within the sampling error of a median of 20 draws (about 0.5 cm). The error is larger than the reported sigma in 19 or 20 of 20 draws, which is what the run recorded (99%).
- **How much of the 2.4 cm is explained: not reproduced.** The model's noise-free bias for the seed-1 handoff view is 4.7 cm, about twice the run's median of 2.4 cm. The run's single handoff value (1.86 cm, pre-fix world B, 55.8 to 56.2 s) is the lowest of the model's 20 draws for that view (minimum 1.87 cm). So either that run's steady offset was about 2.9 cm negative, or the camera in the run differed from the model. The run's neck pose is not logged, so I cannot tell which. Section 6, item 5 is the check that settles it.

Candidate fixes (suggestions only; David decides; section 6): use the beaker's base circle rather than the box centre; or the box centre with a half-height correction; add a bias term to the reported sigma; reject heavily occluded sightings; log one run's boxes and neck pose at handoff to settle the 2.4 cm.

## 2. Method (what was run)

- **Kinematic placement only.** The robot base, pedestal, arms and neck and the beaker are set with `mj_forward`. No physics is stepped. The scene and the stand-in are the real ones: `CameraFrames.capture` (segmentation boxes, believed camera), `PerceptionSource._sighting` (the locator with the hotplate or bench plane and the fusion sigma), `StandInDetector` (the error model). The world's base pose is pinned to the simulator's truth, as the other kinematic experiments do (`base_pose_source.set_setting("sim_truth_stand_in")`, in the script only); the believed base is set per view.
- **Views (12).**
  - `handoff_seed1..3`: the base pose, pedestal and arms at the handoff row of the three Shabbat reference runs (`data/logs/job2_out/pipeline_main_seed{1,2,3}/`, main code, same stances the perception runs use).
  - `grid_d*_b*`: base 0.35, 0.45 and 0.60 m in front of the beaker, beaker at bearing -30, 0 and +30 degrees from the heading (seed-1 pedestal and arms).
- **Noise on:** `PERCEPTION_CFG` as it is in the config, 20 detector draws per view (draw k uses seed k; each draw has its own steady offset, wobble and misses). **Noise off:** a zeroed copy of the config (offset, wobble, blur and glass extras all zero), applied only inside the script. A check confirms the zeroed detector gives the same sighting as the exact box (difference 0 m).
- **Truth:** the `beaker_base` site (the oracle). **Along** = the component along the horizontal line from the camera to the beaker; **side** = perpendicular to it.
- **Pinned geometry checks:** the true camera pose; the ray's first hit on the beaker (the ray steps past the camera's own housing and any other geom); the axis height z_eq whose projection matches the box centre's row; a check that the base centre's own pixel gives zero error (it does: 0.00 cm for all 12 views, so the bench plane and the camera projection are right).
- Bug caught and fixed before the reported run: the first hit initially returned the camera's own housing, which corrupted the ray-hit columns only (the sightings were unaffected). The reported run is the one with the fix.

## 3. Measurements

### 3.1 Noise off vs noise on, per seed (handoff views)

| seed | camera to beaker (horiz.) m | alpha deg | visible | z_eq mm | noise off: error cm (along / side) | noise on: median error cm | noise on: spread (sd) cm | reported sigma (median) cm | draws with error > sigma | lowest of 20 draws cm |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.326 | 51.9 | 91 % | 58 | 4.71 (4.71 / 0.25) | 4.31 | 1.78 | 1.43 | 20 of 20 | 1.87 |
| 2 | 0.402 | 43.0 | 93 % | 52 | 5.84 (5.83 / 0.32) | 5.28 | 2.12 | 1.86 | 20 of 20 | 2.17 |
| 3 | 0.281 | 59.7 | 72 % | 54 | 3.94 (3.89 / 0.68) | 3.58 | 1.54 | 1.37 | 19 of 20 | 0.93 |

Run record for comparison (seed 1 only; seeds 2 and 3 were not run with perception on): 1.86 cm single view at 56.2 s (pre-fix world B; error still steady from 55.8 to 64.9 s); 2.4 cm median over the run (shared chain, after the fix).

### 3.2 Grid views (noise off vs on)

| view | camera to beaker (horiz.) m | alpha deg | visible | z_eq mm | noise off along / side cm | predicted (z_eq x cot alpha) cm | noise on median cm (sd) |
|---|---|---|---|---|---|---|---|
| d0.35, bearing -30 | 0.340 | 50.8 | 59 % | 52.9 | 4.67 / -0.36 | 4.31 | 4.61 (1.76) |
| d0.35, bearing 0 | 0.299 | 54.6 | 95 % | 53.1 | 3.88 / -0.32 | 3.78 | 3.87 (1.81) |
| d0.35, bearing +30 | 0.272 | 56.0 | 47 % | 72.4 | 4.90 / -0.08 | 4.89 | 4.56 (1.44) |
| d0.45, bearing -30 | 0.438 | 43.7 | 88 % | 51.4 | 5.88 / -0.57 | 5.38 | 5.76 (1.92) |
| d0.45, bearing 0 | 0.397 | 46.7 | 95 % | 51.8 | 4.96 / -0.23 | 4.88 | 4.71 (2.03) |
| d0.45, bearing +30 | 0.371 | 48.5 | 86 % | 52.4 | 4.87 / +0.38 | 4.64 | 4.39 (1.94) |
| d0.60, bearing -30 | 0.586 | 35.7 | 94 % | 51.1 | 7.44 / -0.34 | 7.12 | 7.37 (2.19) |
| d0.60, bearing 0 | 0.546 | 37.8 | 93 % | 50.7 | 6.65 / -0.26 | 6.54 | 6.12 (2.29) |
| d0.60, bearing +30 | 0.521 | 38.9 | 94 % | 52.0 | 6.64 / +0.24 | 6.44 | 5.96 (2.21) |

### 3.3 Cause 1: the image point (box centre) and the height of the ray

For each view, the error from the centre ray equals the front-surface term plus the height drop, with residual 0.00 cm (the decomposition is exact). The axis-height prediction z_eq x cot(alpha) matches it to within 0.1 cm in 5 of 12 views, and within 0.5 cm in 11 of 12 (seed 3 is 0.7 cm off: the ray meets the far inner wall of the open-topped beaker, so the front-surface term is +3.3 cm instead of the axis value).

| view | box centre (px) | box bottom edge (px) | base-centre pixel (px) | z_eq mm (box centre on axis) | predicted cm | measured centre-ray cm |
|---|---|---|---|---|---|---|
| handoff seed 1 | 261.0, 197.0 | 261.0, 225.0 | 266.9, 213.6 | 58.1 | 4.56 | 4.65 |
| handoff seed 2 | 228.0, 161.5 | 228.0, 192.0 | 236.1, 179.0 | 52.4 | 5.63 | 5.77 |
| handoff seed 3 | 201.0, 274.0 | 201.0, 302.0 | 214.9, 284.0 | 53.5 | 3.13 | 3.85 |
| grid d0.60, bearing 0 | 342.0, 122.5 | 342.0, 147.0 | 339.9, 137.9 | 50.7 | 6.54 | 6.56 |

- The mid-height suspicion is right: the box centre sits at mid-height (51 to 58 mm, against 50 mm exactly). Using exactly h/2 (50 mm) predicts 0.1 to 0.9 cm less than measured for the unoccluded views (1.5 cm for the 47 % view), so the 1 to 8 mm above mid-height matters.
- Which wall the centre ray meets depends on the view angle. For steeper views (seed 1 at 52 degrees; grid views at about 47 to 55 degrees) the ray enters over the open top and meets the far inner wall low on the beaker (wall 33, height 17 mm; front term +3.3 cm). For shallower views (seed 2 at 43 degrees; grid views at 36 to 44 degrees) it meets the near wall higher up (wall 13, height 86 mm; front term -3.5 cm). The height drop then compensates. This is why the bench hit does not follow the axis exactly (the 0.7 cm seed-3 residual).
- The box bottom edge would give a *negative* error (-0.5 to -3.5 cm: it lands in front of the beaker). It is not the fix.

### 3.4 Cause 2: direction

- Along the line of sight (away from the camera): 3.9 to 7.4 cm in all 12 views.
- Sideways: -0.57 to +0.68 cm; the sign follows the bearing and the wall the ray meets, not a systematic camera offset.

### 3.5 Cause 3: inputs compared with truth

| input | used by the locator | truth | difference | effect on the estimate |
|---|---|---|---|---|
| camera position (believed vs true), all views | base pose from world + encoders | true optical centre (left lens) | 0.03 mm | below 0.05 cm |
| camera orientation | encoder-rounded neck pan and tilt | true neck pose | 0.04 degrees (tilt joint 33.0 degrees; 1 encoder count = 0.088 degrees) | below 0.05 cm (one count of tilt: 0.11 cm; one count of pan: 0.06 cm) |
| left-lens position | the camera body at the left lens (60 mm to the robot's left of the lens midpoint; HEAD_CFG camera_left_offset_mm) | same body in the render | none by design | a 60 mm error would move the estimate 6.0 cm (1 to 1 transfer) |
| bench surface height | 0.960 m (fixture = bench top geom) | 0.960 m top; the beaker base settles to 0.95981 m | 0.19 mm | 0.015 cm |
| base pose at handoff (localizer) | logged error: seed 1 3.8 mm along, 3.9 mm lateral, 0.15 degrees yaw | truth | magnitude only; sign assumed | seed 1 +0.52, seed 2 +0.02, seed 3 -0.28 cm (1 mm of base error = 1 mm of estimate) |

### 3.6 Cause 4: visible fraction

| view | visible | z_eq mm | noise-off error cm |
|---|---|---|---|
| d0.35, bearing +30 | 47 % | 72.4 | 4.90 |
| d0.35, bearing -30 | 59 % | 52.9 | 4.67 |
| handoff seed 3 | 72 % | 53.5 | 3.94 |
| all others | 86 to 95 % | 50.7 to 58.1 | 3.88 to 7.44 |

Only the 47 % view shows the effect: occlusion moves the box centre up (z_eq 72 mm), and the error rises by about 1.3 cm at similar alpha (predicted 4.89, measured 4.90). With 59% visible, the box centre did not move.

### 3.7 Cause 5: viewpoint

- Error grows with horizontal distance and with a shallow view (smaller alpha). Across the grid: distance 0.35 m gives 3.9 to 4.9 cm; 0.45 m gives 4.9 to 5.9 cm; 0.60 m gives 6.6 to 7.4 cm.
- The rule that fits all 12 views is error ~ z_eq x cot(alpha), with z_eq about 5.2 cm. The seed views (camera-to-beaker 0.28 to 0.40 m, alpha 43 to 60 degrees) give 3.9 to 5.8 cm.
- The design plan's 5 to 8 cm prediction (design plan 18.3) falls in this range for the far views (6.5 to 7.4 cm at 0.55 to 0.59 m).

### 3.8 Sensitivity (seed-1 handoff view; one input moved at a time; noise-free centre ray)

| input moved | along cm | side cm | norm cm |
|---|---|---|---|
| neck tilt +1 encoder count | +0.11 | -0.02 | 0.11 |
| neck tilt -1 encoder count | -0.11 | +0.02 | 0.11 |
| neck pan +1 encoder count | 0.00 | +0.06 | 0.06 |
| base +4 mm forward | +0.38 | -0.13 | 0.40 |
| base +4 mm left | +0.13 | +0.38 | 0.40 |
| base yaw +0.15 degrees | -0.01 | +0.12 | 0.12 |
| camera 60 mm to the robot's right (lens midpoint) | -2.04 | -5.64 | 6.00 |
| camera 60 mm to the robot's left | +2.04 | +5.64 | 6.00 |
| bench surface 0.19 mm lower | +0.02 | 0.00 | 0.02 |

Camera position errors transfer 1 to 1 into the estimate. The lens offset is the largest single input, which is why the left-lens geometry matters.

### 3.9 Shares of the error (handoff seed 1, the run's view)

| cause | measured contribution cm | evidence |
|---|---|---|
| box-centre ray, height drop plus front term (true camera, true bench) | 4.65 (99 % of the noise-free error 4.71) | residual 0.00; z_eq 58 mm; predicted 4.56 |
| camera belief (encoder rounding; base truth) | +0.05 | believed minus true camera; position 0.03 mm, angle 0.04 degrees |
| bench height (0.960 vs settled 0.95981) | 0.015 | sensitivity table |
| localizer base error at handoff (sign assumed) | +0.52 | the logged error applied to the believed base |
| steady offset, wobble, misses (noise, zero-mean) | median -0.40 (spread sd 1.78) | 20 draws: lowest 1.87, highest 6.75 |
| run's single view at 56.2 s (pre-fix world B) | 1.86 | = model bias plus one draw of about -2.9 cm; the lowest of 20 draws |

## 4. The one discrepancy I could not resolve

The model's noise-free bias for the three handoff views is 3.9 to 5.8 cm, and for every view in the grid it is 3.9 to 7.4 cm. The run recorded a median of 2.4 cm over time (shared chain), and 1.86 cm at the handoff. Two readings fit:

1. **Noise.** The run is one realization of the steady offsets (one per object, redrawn only after the view turns 10 degrees or moves 0.3 m). Our seed-1 draws reach 1.87 cm, so the run's 1.86 cm is in the tail (1 in 20). The fused median over the run averages a few draws, so a 2 cm shortfall is possible but not likely.
2. **Camera or scene.** The model's camera is the home neck (tilt joint 33 degrees, 50 degrees below level, pan 0). Nothing in `src/` commands the neck during the pipeline (`HeadController` holds its home setpoint), so home is the right assumption, but the run's neck pose is not logged. To reproduce 2.4 cm the view would need to be about 16 degrees steeper (neck about 66 degrees below level instead of 50). A servo sag of that size is not expected from the servo gains (kp 1000 N m per rad), but I did not measure the sag.

The two can be separated by the check in section 6, item 5.

## 5. Assumptions and choices (where the brief was open)

- "Box centre" is (u0+u1)/2, (v0+v1)/2 on the pixel edges, from `boxes_from_segmentation`. "Box bottom edge" is v1 at the centre column.
- Truth is the `beaker_base` site. The bench plane is `bench_top_z` (0.960 m).
- "Along" and "side" are measured in the horizontal plane, against the camera-to-beaker direction.
- The neck is at home in every view: no neck pose is logged and nothing commands it. The arms are the logged handoff values at 4 decimals (they only affect occlusion).
- The localizer's base error sign is unknown. I applied the summary's along and lateral components as believed minus true, in the base frame. It is the one term added to the decomposition (up to 0.5 cm); the sensitivity table covers the 4 mm case.
- The noise-on draws (seeds 0 to 19) are not the run's own draws, which depend on the whole run's history. Each view's 20 draws are the distribution, not a replay.
- `CLAUDE.md` says the eagle camera has no neck, but `src/robot_specs.py` (HEAD_CFG) and `src/head.py` put the camera on the neck's tilt link. I used the code. The CLAUDE.md line is out of date; not changed here.
- Seeds 2 and 3 were not run with perception on (only seed 1 was). Their numbers are predictions from kinematic placement at the Shabbat stances.

## 6. Candidate fixes (suggestions only; David decides; nothing built)

1. **Image point.** (a) Use the beaker's base circle: fit the visible bottom ellipse and locate the centre of the base. This gives zero error in this model (base-centre pixel check, 0.00 cm). (b) Keep the box centre but move the ray back by half the catalog height along the ray: residual 0.1 to 1.5 cm across the grid, with the remaining part from the wall the ray meets. (c) The box bottom edge: not recommended (-0.5 to -3.5 cm).
2. **Sigma.** Add a bias term to the reported sigma. The reported 1 sigma (1.1 to 2.4 cm) is smaller than the noise-free error (3.9 to 7.4 cm) in every view.
3. **Occlusion.** Reject or down-weight sightings with less than about 60 % of the beaker visible (one view at 47 % moved the box centre by 1.3 cm).
4. **Camera.** Confirm the left-lens offset (60 mm; 1 to 1 into the estimate). Keep the base's localizer error in view (4 to 8 mm, about 0.5 cm).
5. **Check the run against the model.** Log, in one perception run, the beaker box pixels, the neck readings and the believed camera pose for the first five detection frames at handoff. Compare them with this script's prediction for the same base pose. This settles section 4.

## 7. Needs David (decisions the fix will need)

1. Which image point the locator uses (1a base circle, 1b half-height correction, or another).
2. Whether the reported sigma gets a bias term, and how it is set (item 2).
3. The minimum visible fraction for a sighting (item 3).
4. Whether to add the logging in item 5 (new log fields are a design decision).
5. Whether to settle the 2.4 cm versus 4.7 cm difference (section 4) before choosing a fix.
6. Confirm the left-lens offset from the CAD (item 4).

## 8. Tests and runs

- `experiments/perception_bias_diagnosis.py`: exit 0, log `data/logs/perception_bias_diagnosis_20261213_0340.log`. Prints the tables; writes the CSV and JSON files above. The EGL teardown message at exit is harmless (the process exits 0).
- Pure stand-in tests (no scene): `perception_locator_test`, `perception_detector_test`, `perception_fusion_test`, `perception_switch_test`: all PASS (exit 0). No `src/` file changed, so these confirm the stand-in is unchanged.
- Not run: the full suite (not requested); any perception episode (ON seeds 2 and 3 never ran; the 2.4 cm figure is from the earlier runs); the physics-stepped runs. The OFF byte-identity check is unchanged because no code changed.
