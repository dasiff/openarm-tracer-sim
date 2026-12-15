# Detector reports every known kind in view (item 2c, Dec 14 run)

Branch `p2c-detector-kinds` (from main 1f59a48). Decided by David 2026-12-14: the stand-in detector behaves like an open-vocabulary detector (GroundingDINO-like): it reports every object in view whose kind is known, with errors that depend on the kind. Unknown things are not reported. All new values are PROVISIONAL. Rows M720 to M723; design plan section 18.11; README perception paragraph.

## 1. What was built

| step | commit | what |
|---|---|---|
| 1 | 7666ee3 | Detector: reports only known kinds (`PERCEPTION_CFG["known_kinds"]`), per-kind error values (`per_kind`), own random stream for each kind other than the beaker (M720 to M722). |
| 2 | 87eea48 | Source: other known kinds located on the bench top with their known height, recorded, NOT fused (M723). Kinds log `perception_kinds_log.csv` (with `--perception`). `oracle.body_position`. New test `experiments/perception_kinds_test.py` (31 checks), in `run_tests.sh`. |
| 3 | 9152a27 | Read-only measurement script `experiments/detector_kinds_study.py`. |
| 4 | 47f54da | Docs: design plan 18.11, rows M720 to M723, README. |

### 1.1 Known kinds (M720, PROVISIONAL)

The scene's labelled bodies that map to kinds in `OBJECT_CATALOG` (src/safety_filter/config.py), read from `src/perception/camera_frames.py` (the `geom_to_object` map is built from the `object_bodies` dict, one body per label):

| kind | scene body | reported | why |
|---|---|---|---|
| beaker | `task_beaker` (BEAKER_CFG) | yes (as before) | the object the chain tracks |
| hotplate | `task_hotplate` | yes (new) | a catalogue kind with a body; a fixture in the world model |
| bench_top | (lab-map fixture, not a body) | no | a surface: the support plane of the locator, not an object |
| loose furniture, unlabelled scene objects (M385) | free bodies | no | unknown kinds: no label, so no box |

So in this scene the prompt set is {beaker, hotplate}. This is the agent's choice of the set; David decides the open list (see "Needs a decision").

### 1.2 Per-kind errors (M721, PROVISIONAL)

| kind | offset sd (px) | wobble sd (px) | miss curve (px) | basis |
|---|---|---|---|---|
| beaker | 3 | 2 | 50 to 400 | unchanged: David's Dec 8 values (clear glass, see-through edges, glass factor 1.5 applies only to the beaker) |
| hotplate | 2 | 1 | 25 to 200 | guess: an opaque box (alpha 1, no see-through) with straight edges, so sharper edges than the glass beaker: two thirds of the beaker's steady error, half its wobble; the plate is larger and opaque, so its miss curve is half the beaker's pixel thresholds |

False alarms: the code has one global `false_alarm_rate`, held at 0 and refused above 0 (not built). It stays global, not per kind.

### 1.3 Beaker unchanged

- The beaker keeps the run's detector stream (M722). Checked against the pre-change detector (`git show 1f59a48:src/perception/detector.py`, one-off script in the scratch folder): 223 of 223 beaker detections identical (box, centre, pixels, sigma, offset sigma, ready time), with and without a hotplate in view.
- At source level (`perception_kinds_test.py` check 6): the beaker's fused objects, detection count and sightings are the same with and without a hotplate in view (noise on).
- The default pipeline (`PERCEPTION_CFG["source"] = "sim_truth"`) does not call the detector, the source or the kinds log. The byte check is run by the manager; it is not claimed here.

### 1.4 What is fused and what is only logged

- Beaker: fused as before (matching, moved rule, world-model entry).
- Hotplate and any other known kind: located on the bench plane with the known height (the mid-height ray of row M700; known height 0.06 m for the hotplate from OBJECT_CATALOG) and kept as a record. Written to `perception_kinds_log.csv` next to `perception_log.csv` when the pipeline runs with `--perception`. Columns: box, pixels, centre, sigma (px), located point, sigma (m), grazing angle, ORACLE body position and the horizontal error.
- Not fused, not in the world model. The fusion code is label-generic, but the world model writes its entries from its own code (one beaker entry; fixtures from the simulator, the hotplate included). A fused hotplate would duplicate the truth fixture. See "Needs a decision".

## 2. Measurement (read-only)

Script `experiments/detector_kinds_study.py` on the locator study's scene and views (`place_view` from `experiments/locator_uncertainty_study.py`). 9 views: base 0.5, 0.8, 1.2 m from the beaker; beaker bearing -30, 0, +30 deg; pedestal 0.25 m; no tilt offset. Each view: the stand-in camera's own capture, 10 detector draws (a new detector per draw), and one draw with every error off. Errors: horizontal distance of the located point from the truth (beaker: `beaker_base` site; hotplate: its body origin, on the bench top). Log: `data/logs/detector_kinds_20261214_2223.log`; output `data/detector_kinds/summary.json` (git-ignored). Run through run_capped at CAP_GB=4; exit 0; about 8 s of compute.

| view | beaker px | hotplate px | beaker detected | hotplate detected | beaker error, noise on (cm, median) | hotplate error, noise on (cm) | beaker, geometry only (cm) | hotplate, geometry only (cm) |
|---|---|---|---|---|---|---|---|---|
| d0.50 b-30 | 918 | 5290 | 10/10 | 10/10 | 1.73 | 1.53 | 1.71 | 1.05 |
| d0.50 b+0 | 1098 | 4238 | 10/10 | 10/10 | 1.49 | 2.77 | 0.20 | 2.63 |
| d0.50 b+30 | 1206 | 4009 | 10/10 | 10/10 | 1.40 | 1.01 | 0.22 | 0.30 |
| d0.80 b-30 | 903 | 4742 | 10/10 | 10/10 | 2.12 | 2.02 | 0.28 | 1.38 |
| d0.80 b+0 | 637 | 2512 | 10/10 | 10/10 | 1.87 | 3.56 | 0.13 | 3.21 |
| d0.80 b+30 | 871 | 2543 | 10/10 | 10/10 | 1.60 | 5.44 | 0.22 | 5.29 |
| d1.20 b-30 | 491 | 2089 | 10/10 | 10/10 | 2.81 | 2.85 | 0.21 | 2.02 |
| d1.20 b+0 | 335 | 1111 | 8/10 | 10/10 | 2.86 | 6.67 | 0.52 | 6.16 |
| d1.20 b+30 | 485 | 1269 | 10/10 | 10/10 | 2.30 | 2.08 | 0.34 | 1.93 |

Totals over the 90 draws: beaker 88 detected, hotplate 90 detected.

Reading the table:
- Every known kind in view was reported in every draw where it was visible; the two beaker misses are at 335 px (the miss curve gives 19 % there).
- The hotplate's geometry-only error is 0.3 to 6.2 cm, largest where the view is oblique (0.8 m, bearing +30 deg: 5.3 cm). It is not noise: with every error off the located point is still that far from the plate's origin. The cause is the shape: the plate is a wide flat box (0.18 m square, 0.068 m high), and the centre of its image box does not lie over the mid-height point of its centre (the top face and the base project to different places). The known-height ray (M700) fits a tall round object (the beaker: 0.1 to 0.5 cm geometry-only in 8 of 9 views) and fits this flat box poorly.
- The beaker's noise-on median is 1.4 to 2.9 cm in these views, with 0.1 to 1.7 cm from geometry alone. The 1.7 cm at 0.5 m, bearing -30 deg is the largest geometry-only value of the beaker; not investigated here.

## 3. Tests

Each test through `SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh`, one at a time, 150 s apart (driver `data/logs/p2c_tests_20261214_2222/driver.sh`; summary `data/logs/p2c_tests_20261214_2222/summary.txt`).

The queue ran 22:22 to 00:08 UTC; most of that was waiting for memory (other jobs held 6.8 GB of the 8 GB budget). Every test exited 0 (section 3.1). `four_doors_guard_test.py` needed no change to its pins (the modules it lists for the perception stand-in are unchanged).

Test edit: `experiments/perception_detector_test.py` uses the label "cup" for its generic opaque object. An unknown label is now not reported, so the test's config declares "cup" (and "hotplate", so the per-kind entries pass the detector's check) as known kinds. The labels, checks and expected values are unchanged.

### 3.1 Queue results (all exit 0; all run through run_capped at CAP_GB=4, peak RSS 16 to 182 MB in the logs)

| test | result | checks |
|---|---|---|
| perception_detector_test | exit 0 | all |
| perception_locator_test | exit 0 | all |
| perception_fusion_test | exit 0 | all |
| perception_switch_test | exit 0 | all |
| perception_no_peek_test | exit 0 | all (the log's direct-read rule holds: the kinds log reads the truth only through oracle.body_position) |
| perception_shared_source_test | exit 0 | 21 of 21 |
| perception_camera_log_test | exit 0 | all |
| perception_kinds_test (new, in run_tests.sh) | exit 0 | 31 of 31 |
| four_doors_guard_test | exit 0 | all; no pin moved |

Logs: data/logs/p2c_tests_20261214_2222/ (one per test; summary.txt).
Not run: the full suite (not asked); the pipeline episode with `--perception` (not asked; it is a 6 GB job). The byte check (manager).

## 4. Needs a decision

1. **The prompt set (M720).** Is the open-vocabulary list the scene's kinds with a body (now: beaker, hotplate)? Options: (a) keep; (b) add bench_top as a reported surface (it would be a huge box; probably not); (c) add a kind per loose object class (none has a catalogue kind now).
2. **Whether other kinds enter the world model (M723).** Options: (a) keep logging only (current); (b) fuse them as objects with their own ids (`hotplate_0`) and keep the fixture as truth: two hotplate entries, a decision on which one the stance and the grasp code read; (c) replace the hotplate fixture with the perceived one once perception is the source: changes the fixture's source for the stance and grasp code (an interface change, larger).
3. **The hotplate's located point (section 2).** The known-height ray is biased by 0.3 to 6 cm for this flat box. Options: (a) take the hotplate's top face (its `hotplate_top` site, the world entry's convention) as the traced plane with a flat-box bias term like M710; (b) keep the mid-height rule and inflate the hotplate's sigma by the measured bias (a number from this table); (c) accept it (the per-kind sd is the only error model).
4. **The hotplate's per-kind values (M721).** They are guesses (2 px, 1 px, 25 to 200 px). Measurement on the real network, or David's values.
5. **One body per kind.** The camera labels one body per kind, so two objects of one kind would merge into one box. The task has one beaker and one hotplate. If more objects of a kind are needed, the labelling must become per object (geom to object id), a change to `camera_frames.py` and the detector's boxes.
6. **Support of other kinds.** Only the bench plane is tried. An object standing on the hotplate would be located 6 cm too low. Options: try the hotplate top as the beaker does (the plate-footprint rule), or leave it until an object stands on the plate.

## 5. Not done

- The byte check (manager).
- Real-network numbers (no real detector).
- Fusion of other kinds (needs decision 2).
- False alarms per kind (not built; global value stays 0).
