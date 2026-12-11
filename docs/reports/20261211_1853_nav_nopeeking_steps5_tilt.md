# Navigation no-peeking step 5 (N3 tilt sensor, N8 localizer follow tests): build report

Date: 2026-12-11 18:53. Branch nav-nopeeking-35 (worktree openarm-tracer-sim-nav35), on top of ac17d2c. Plan: docs/reports/20261211_1840_nav_nopeeking_steps35_plan.md (steps 5 and N8). Decision row NAV-16 (PROVISIONAL values). NOT committed (David's instruction). No MuJoCo scene was loaded.

## Files

- New: src/tilt_sensor.py (TiltSensor, lean_trips; SENSOR SIMULATOR, reads base_link through robot_sensors.link_pose only).
- New: experiments/tilt_sensor_test.py (pure, 19 checks).
- New: experiments/nav_follow_localizer_test.py (from nav_follow_sim_test.py; no pin).
- New: experiments/nav_pipeline_follow_localizer_test.py (from nav_pipeline_follow_test.py; no pin).
- Changed: src/robot_specs.py (TILT_SPECS: sd_deg 0.1, bias_deg 0.0, PROVISIONAL).
- Changed: src/localizer_setup.py (seeds_for gains "tilt" = S+5; the other seeds unchanged; make_localizer_runtime builds the TiltSensor).
- Changed: src/localizer_runtime.py (optional tilt argument, stored as self.tilt; no effect on the filter).
- Changed: src/staging_source.py (localizer mode: lean read once per tick from the tilt sensor; sim-truth lean path unchanged; check via lean_trips).
- Changed: experiments/mpvi_pipeline_test.py (main returns the episode summary; no check changed).
- Changed: experiments/four_doors_guard_test.py (re-keyed, see below), experiments/run_tests.sh (3 entries added), docs/mpvi_decisions.md (NAV-16), docs/design_plan.md (N3, N8 bullets), README.md (localizer section), docs/progress.md.

## Test results (run here)

- experiments/tilt_sensor_test.py: 19/19 (noise mean and sd over 9000 reads, peak 0.40 deg; bias; seeded repeat; true lean through the stub door; lean 1.2 trips, 0.8 and 1.0 do not; seeds).
- experiments/four_doors_guard_test.py: PASS (both checks). Known-open reads: 100 in 13 modules, staging_source 12 (unchanged from step 4).
- Pure, unchanged: nav_n7_forward_gate_test 11/11, nav_planner_map_test 16/16, nav_follow_test 10/10, nav_core_test (no --sim) 27/27.
- py_compile of all changed files: OK. Import check of both new localizer tests: OK (no scene load).

## Guard re-keying (staging_source.py; shift from the inserted lines)

- ROBOT MODEL: 518 to 521 (base_link name), 539 to 542 (base bodies), 540 to 543 (arm geoms).
- LABELS: 541 to 544 (geom_bodyid, ROBOT MODEL label), 544 to 547 (bench name lookup, ORACLE), 544 to 547 (geom_bodyid, ORACLE).
- Total: 6 keys re-keyed, every one by +3 lines (the shift from the 1-line docstring change at 41, the import at 77, the tilt read at 481 and the lean_deg changes). No label text changed.

## Queue commands (not run)

Run from /home/vboxuser/projects/openarm-tracer-sim-nav35 in tmux (rule 3), logs under data/logs/:

1. Localizer follow test (follow on, as the suite runs it):
   `tmux new-session -d -s nav35_follow_loc 'cd /home/vboxuser/projects/openarm-tracer-sim-nav35 && source .venv/bin/activate && MUJOCO_GL=egl CAP_GB=4 bash experiments/run_capped.sh data/logs/nav_follow_localizer_test_$(date +%Y%m%d_%H%M%S).log python experiments/nav_follow_localizer_test.py --only on'`
   (Drop `--only on` to also run the follow-off localizer baseline.)
2. Localizer pipeline follow test:
   `tmux new-session -d -s nav35_pipe_loc 'cd /home/vboxuser/projects/openarm-tracer-sim-nav35 && source .venv/bin/activate && MUJOCO_GL=egl CAP_GB=4 bash experiments/run_capped.sh data/logs/nav_pipeline_follow_localizer_$(date +%Y%m%d_%H%M%S).log python experiments/nav_pipeline_follow_localizer_test.py'`
3. transit_clearance_test (pinned to sim truth; must be unchanged):
   `tmux new-session -d -s nav35_transit 'cd /home/vboxuser/projects/openarm-tracer-sim-nav35 && source .venv/bin/activate && MUJOCO_GL=egl CAP_GB=4 bash experiments/run_capped.sh data/logs/transit_clearance_$(date +%Y%m%d_%H%M%S).log python experiments/transit_clearance_test.py'`
4. One localizer staging run, to see the lean field (summary.json, staging report, max_base_lean_deg_by_phase):
   `tmux new-session -d -s nav35_lean 'cd /home/vboxuser/projects/openarm-tracer-sim-nav35 && source .venv/bin/activate && MUJOCO_GL=egl CAP_GB=4 bash experiments/run_capped.sh data/logs/loc_lean_s1_$(date +%Y%m%d_%H%M%S).log python experiments/localizer_remembered_staging.py --level realistic --seed 1 --out data/nav35_lean_s1'`

## Decisions and open points (for David)

- NAV-16 values: sd 0.1 deg and bias 0.0 deg are PROVISIONAL. Reason for sd: MEMS-class noise; 9000 reads (60 s at 150 Hz) give an expected peak of about 0.4 deg, under the 1.0 deg limit. Bias assumed calibrated.
- No debounce on the lean limit: one reading over 1.0 deg fails the stage. A true lean of 0.9 deg would fail about 16 % of reads. Not built; decide whether the check should need consecutive readings.
- The pinned 1 cm and 1 deg checks of the pinned follow tests are kept only in the pinned tests. The localizer tests report the arrival and handoff errors (oracle numbers) against 2 cm and 1 deg and do not fail on them. Pass criteria: outcome, DRIVE lean under 1 deg, no replan and cross-track under 5 cm. Your call whether the handoff error should be a pass check at 2 cm and 1 deg.
- In localizer mode the lean check now sees the tilt, so localizer runs (follow off too) change by design. Pinned runs are meant to stay byte-identical; not verified (no scene run).
- The localizer seeds dict gains a "tilt" key; any log that dumps the seeds shows one more entry in localizer runs only.
- Not built: bias model; the tilt is not used by the estimate or the belt.
- Not checked by me: localizer_test and localization_map_test (scene), and the pipeline replay of the localizer run (the recording replay is part of mpvi_pipeline_test's checks).
