# Pre-drive ghost isolated and fixed; locator sigma coverage (overnight step 1a, 2026-12-20)

Branch `step1-a-ghost-calibration` (from `overnight-locator-fix`). Rows M900 (frame pose gate) and M901 (occlusion term), both PROVISIONAL. Only `src/perception/*` and `PERCEPTION_CFG` changed; perception is off by default and nothing outside the perception chain reads the new code.

## 1. The ghost: cause

Not a mislabelled geom. The beaker label belongs to the beaker's own 50 geoms (`task_beaker_wall_0..47`, bottom, liquid) and nothing else. The dump (`experiments/locator_ghost_dump.py`, real pipeline `--perception` seed 1 cut at 1.6 s; output `data/ghost/dump2_seed1/segmentation_dump.json`, log `data/logs/ghost_dump2_s1_*.log`) shows three camera frames, t = 0.0, 1.4 and 1.6 s:

| frame | rendered (true) camera | believed camera | true base (qpos) | beaker pixels | box |
|---|---|---|---|---|---|
| t = 0.0 | (0.057, 0.060, 1.772), looking +x | (0.561, 3.326, 1.705), looking +y | (0, 0, 0.22): the model's default place | 447 (45 of the 48 wall geoms, world position (1.0, 0.66)) | (168, 114, 193, 142) |
| t = 1.4 | (0.640, 3.457, 1.704) | (0.561, 3.326, 1.704) | (0.7, 3.4): the start pose | 0 | none |
| t = 1.6 | same | (0.564, 3.328, 1.704) | same | 0 | none |

The first frame is captured at sim time 0, when the world model is first refreshed, before `run_loop` spawns and settles the robot (the loop's first tick is at 1.4 s). At that instant the simulator still shows the robot at its default place at the origin, 3.3 m from where the world model already believes the base is. The image is real and does contain the beaker (the camera at the origin looks at (1.0, 0.66)), but it is located with the believed camera of the start pose; the box lands 1.2 to 1.4 m in front of the believed camera, on open floor, 3.6 m from the true beaker. At 1.4 s the true beaker is behind the camera and not in view (0 px), as the 2b report found. So: a frame rendered from one place and located from another. Seed 2 has the same first frame (same start).

## 2. The fix (M900)

`CameraFrames.capture` (the only module that reads truth) drops a frame whose rendered camera is more than `PERCEPTION_CFG["frame_pose_gate_m"]` = 1.0 m from the believed camera: no boxes, `visible_spots_fn` says False everywhere (no spot claimed seen empty), `CameraFrame.valid` False. 1.0 m is far above the localizer's errors seen (0.15 and 0.22 m at the start in seeds 1 and 2) and far below the ghost's 3.3 m. Limit: a robot more than 1 m lost would get blank frames (not a case in these runs).

After the fix (`experiments/locator_ghost_dump.py`, same pipeline):

- seed 1 and seed 2, cut at 3.0 s: frame t = 0 has no boxes in both; the perception log is `absent` for every row (`data/ghost/fixed_seed1`, `fixed_seed2`; logs `data/logs/ghost_fixed_s{1,2}_*.log`, exit 0).
- seed 1, cut at 60 s (`data/ghost/fixed60_seed1`, log `data/logs/ghost_fixed60_s1_20261220_034*.log`, exit 0): `absent` until 35.4 s; the first sighting is the real beaker (error 5.0 cm, sigma 4.9 cm), confirmed at 35.8 s; at 60 s error 0.35 cm, sigma 1.13 cm. The largest error of any non-absent row is 5.0 cm (before: 3.64 m).

Test: `experiments/perception_frame_gate_test.py` (new, real scene, kinematic placement): an agreeing frame (even 18 cm and 2 deg off) is valid with the same boxes; 3 m off is invalid, no boxes, no spot seen; the oracle pose is still carried; the expected box matches the rendered one.

## 3. Coverage of the sigma

Study: `experiments/locator_uncertainty_study.py` (135 views, 20 draws each, 2,327 detections; 17 s; logs `data/logs/locator_uncertainty_{fixed,raw,after,far}_*.log`, samples `data/locator_uncertainty/samples_{raw,after,far}.csv`). The ghost fix does not touch these views (kinematic captures), so "fixed" reproduces the 2b report to the digit. Test line: 2.45 sd of the 2-D Mahalanobis error (95 %), across sd = pixel part x sin(grazing).

The weak cell was occlusion (arms in front of the beaker: box cut short, centre moved up to 5 cm). Added the visibility term (M901): the expected box of an unobstructed cylinder at the located place (bounding box of the two projected rim circles, clipped to the image) against the detection's box; extra pixel sd = 0.577 x half the larger shortfall, in quadrature (0.577 = 1/sqrt(3): the sd of a centre uniform within the +-half-shortfall bound). Uses only the detection's box and the located place; goes in the fusion floor. `box_bias_coef` 0.25 (M710) is the base, unchanged. Coefficient sweep on the same sightings (offline from the samples): 0.5 / 1.0 give 98.2 / 98.6 % overall and worst cell 96.7 / 96.9 %; 0.25 leaves the weak cell at 93.2 %; 0.577 chosen on the principle, not tuned.

### 3.1 By range (2-D coverage; sigma median in cm)

| range | n | M710 state (before this task): sigma, 2-D | now: sigma, 2-D |
|---|---|---|---|
| 0.0 to 0.6 m | 490 | 2.49, 96.5 % | 2.50, 98.8 % |
| 0.6 to 1.0 m | 942 | 1.91, 94.1 % | 2.16, 99.2 % |
| 1.0 to 1.5 m | 662 | 2.63, 97.1 % | 2.64, 97.1 % |
| 1.5 m and more | 233 | 4.12, 97.0 % | 4.14, 97.0 % |
| all | 2,327 | 2.46, 95.7 % | 2.48, 98.3 % (iso 99.7 %) |

### 3.2 By grazing angle

| grazing | n | before: 2-D | now: 2-D |
|---|---|---|---|
| 0 to 15 deg | 83 | 97.6 % | 97.6 % |
| 15 to 25 deg | 545 | 97.4 % | 97.4 % |
| 25 to 40 deg | 648 | 98.0 % | 98.1 % |
| 40 to 91 deg | 1,051 | 93.3 % | 98.9 % |

### 3.3 Cells, 2-D coverage before / now (n)

| range \ grazing | 0 to 15 | 15 to 25 | 25 to 40 | 40 to 91 |
|---|---|---|---|---|
| 0.0 to 0.6 m | - | - | 98.0 / 98.0 (149) | 95.9 / 99.1 (341) |
| 0.6 to 1.0 m | - | 99.3 / 99.3 (141) | 98.4 / 98.8 (246) | 90.8 / 99.3 (555) |
| 1.0 to 1.5 m | - | 96.9 / 96.9 (254) | 97.6 / 97.6 (253) | 96.8 / 96.8 (155) |
| 1.5 m and more | 97.6 / 97.6 (83) | 96.7 / 96.7 (150) | - | - |

Lowest cell now: 96.7 % (1.5 m and more, 15 to 25 deg; and 1.0 to 1.5 m, 40 to 91 deg, 96.8 %). All cells are at or above 95 %. Occluded detections (box shortfall over 3 px, 271 sightings in 19 views): 77.5 % to 98.9 %. Median sigma moves by +0.85 % overall (2.457 to 2.478 cm; +13 % in the 0.6 to 1.0 m cell, 1.91 to 2.16 cm; corrected by the verifier), p90 by +4 %, p99 x2.3 (only occluded sightings widen).

### 3.4 Far shallow views (extra check, `--far`: distances 2.5 and 3.2 m added)

`data/locator_uncertainty/samples_far.csv`: ranges to 3.3 m, grazing down to 6.1 deg; 2,434 detections (1,346 misses: the beaker is small there). The 107 detections at 2.5 m and 3.2 m: 100 % 2-D coverage (grazing 6 to 16 deg). Grazing 0 to 15 deg all views: 162 sightings, 98.8 %; 1.5 m and more x 0 to 15 deg cell 98.8 %. Not tested beyond 3.3 m or below 6 deg, and the cylinder model's pull exceeds the bias bound below about 10 deg at ranges above 0.8 m (2b report section 7); the sim's data do not show it as a coverage loss at 6 to 10 deg (35 sightings, 100 %), but the sample is small.

## 4. Camera pose in the detection log

Verified in code and in a log. `source._capture_record` keeps the believed position and forward direction and the oracle ones for every detection frame; `src/perception/log.py` writes `camera_x/y/z`, `camera_fwd_x/y/z`, `oracle_camera_*` and `camera_capture_t_s` in every row. In `data/ghost/fixed_seed1/perception_log.csv` the header has all 13 columns and the rows are filled (for example t = 1.4: camera (0.561, 3.326, 1.704), forward (0.022, 0.642, -0.767); oracle (0.640, 3.457, 1.704)). `perception_camera_log_test.py` exit 0. Nothing to fix. (An invalid frame still logs both poses; the log has no validity column.)

## 5. Tests (all exit 0; logs `data/logs/a1_test_*.log`, summary `data/logs/a1_tests_summary.txt`)

perception_frame_gate_test (new), perception_locator_test (9 new checks: expected box, shortfall, quadrature, zero gives the old sigma exactly), perception_switch_test, perception_no_peek_test, perception_shared_source_test, grounding_test, perception_detector_test, perception_fusion_test, perception_camera_log_test, perception_kinds_test. The first four named in the brief also pass (perception off path unchanged: the changed modules are used only when the source is `perception`).

## 6. Needs a decision / unresolved

1. Gate value 1.0 m (M900) and occlusion_coef 0.577 (M901): PROVISIONAL, mine.
2. The gate uses the true camera pose (inside the stand-in, the only truth reader). It also blanks a frame if the robot were really lost by more than 1 m; an alternative is to make the world model's first refresh wait until the loop has spawned the robot (an episode-runner change, outside src/perception/, not done).
3. The occlusion term assumes the hidden strip moves the centre either way; a horizontal shortfall is mapped through the same along/across split (sd across = pixel part x sin(grazing)), which the data support (all cells at least 96.7 %) but is not derived for a horizontal cut.
4. Only the beaker (known radius) gets the term. Boxes and unknown kinds are unchanged.
5. Study "before" columns in the tool's tables are the pre-M710 formula; the "before this task" (M710 state) column above comes from `samples_raw.csv` (occlusion off) and `samples_fixed.csv`.
