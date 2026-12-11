# Job 13 step 2: perception stand-in behind the switch (branch perception-standin)

Status: built, NOT committed (David reviews the diff). No scene loaded; pure tests and py_compile only.

## Files
- New: src/perception_source.py (switch), src/perception/camera_frames.py (PERCEPTION STAND-IN, the only object-state reader), src/perception/source.py (PerceptionSource), src/perception/log.py (passive log, ORACLE column), experiments/perception_switch_test.py, experiments/perception_no_peek_test.py.
- Changed: src/world_model.py (SimGroundTruthSource objects flag, make_sim_world_model dispatch; sim_truth path unchanged), src/oracle.py (beaker_position), src/stance_select.py (trial pinned to truth), src/full_check.py and src/stance_checks.py (comments only), experiments/pipeline_pick_place_run.py (--perception; summary key and log only with the flag), experiments/four_doors_guard_test.py (camera_frames category), experiments/run_tests.sh, README.md, docs/design_plan.md (section 18 marker, 18.8 build notes), docs/mpvi_decisions.md (M550), docs/progress.md.

## Tests (pure)
- perception_switch_test: PASS (switch, factory dispatch with recorders, PerceptionSource with a stub camera: 3-sighting gate, delay and rate, held follow and release, no fall-back, spot test).
- perception_no_peek_test: PASS (AST scan; planted-read self-check).
- perception_detector_test, perception_locator_test, perception_fusion_test: PASS.
- four_doors_guard_test: PASS.

## Open for David
1. Locator bias (most important): tracing the box centre puts the estimate 4.5 to 8 cm away from the camera for the beaker seen obliquely (0.1 m tall, 0.07 m wide). Options: box bottom edge, or box centre with the object's height. Not changed.
2. Loose furniture stays sim truth under the switch.
3. The pipeline may ask for the beaker before its third sighting (about 0.55 s).
4. The detector seed is 0 + seed_offset (no run seed reaches it).
5. Not exercised: the camera render and believed-pose path (needs a scene run).

## Commands for David (scene runs, through the memory queue)
(a) Switch-OFF byte check: run `experiments/pipeline_pick_place_run.py --seed 1 --out <dir>` at a6a7dc9 and in this worktree without the flag, through `experiments/run_capped.sh`; then `cmp` the episode_log.csv, summary.json and any recording between the two folders.
(b) One switch-ON episode: `bash experiments/run_capped.sh <log> python experiments/pipeline_pick_place_run.py --seed 1 --out <dir> --perception`; check perception_log.csv and summary.json ("object_source": "perception").
