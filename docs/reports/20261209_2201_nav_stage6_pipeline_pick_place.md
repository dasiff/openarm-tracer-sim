# Navigation stage 6: end-to-end pick-and-place on the robot's estimate (item 5)

Branch navigation-localizer, NOT pushed. Written for: David (reviewer of the navigation module). Continues docs/reports/20261209_1840_nav_stage6_remembered_start.md, whose pick-and-place section used the TEST cheat arm stage and is corrected there.

## Summary

- The real end-to-end pick-and-place succeeds in all six runs: the scripted MPVI pipeline (the fixed plan with the scripted pick and place skills, the stance search, no cheat stage), realistic odometry, the remembered start, seeds 1 to 3, once with base_pose_source "localizer" and once with "sim_truth_stand_in" (same seeds).
- Localizer: no lost-again in any run; parking to the chosen stance 0.55 to 0.98 cm; estimate error while tracking mean 0.57 to 0.71 cm, worst 1.7 to 2.5 cm.
- Sim truth: parking 0.38 to 0.56 cm. The place offsets differ from the localizer runs by 0.9 cm (seed 1, in x), 0.1 cm (seed 2) and 0.3 cm (seed 3, largest component); seed 1 is the outlier.
- Bug found in this stage's harness and fixed: the parking error was measured to TASK_CFG's staging stance, not to the stance the pipeline drew (the first seed 1 run read 36 cm "off" while its success check passed). The seed 1 localizer run was rerun after the fix; the superseded output is kept (data/nav10/pipeline/superseded_parkingmetric_loc_realistic_s1, not committed).
- Not shown: that every arm target is computed from the estimate. See "Not done".

## Table

Source: data/nav10/aggregate_pipeline.py (reads each run's summary.json, episode_log.csv, the safety-filter recording and the run log). Outcome for every run: SUCCESS; reason: the success check passed and the plan finished, no fail reason.

| seed | base pose source | outcome | parking to the chosen stance (cm); heading (deg) | grasp offset: beaker centre in the base frame at CLOSE (x, y cm) | place offset: beaker base in the hotplate top frame (x, y cm) | safety-filter stops (HOLD ticks) | lost again |
|---|---|---|---|---|---|---|---|
| 1 | localizer (remembered start) | SUCCESS | 0.59; +0.04 | +36.5, +16.6 | -0.93, -0.37 | 1 (13) | 0 |
| 2 | localizer (remembered start) | SUCCESS | 0.55; -0.23 | +42.1, +23.2 | -0.38, -0.45 | 1 (8) | 0 |
| 3 | localizer (remembered start) | SUCCESS | 0.98; +0.26 | +46.5, +24.7 | -0.39, -0.43 | 1 (2) | 0 |
| 1 | sim_truth_stand_in | SUCCESS | 0.38; +0.18 | +36.5, +16.3 | -0.07, -0.20 | 1 (5) | n/a |
| 2 | sim_truth_stand_in | SUCCESS | 0.54; +0.15 | +42.4, +23.6 | -0.26, -0.47 | 1 (8) | n/a |
| 3 | sim_truth_stand_in | SUCCESS | 0.56; +0.15 | +46.4, +25.1 | -0.05, -0.27 | 0 (0) | n/a |

Other figures (localizer runs): remembered start turned 96.0, 126.4 and 89.1 deg, handover at 21.7, 24.4 and 22.0 s; estimate error while tracking, mean 0.71, 0.57, 0.63 cm, worst 1.72, 1.78, 2.48 cm; heading error worst 1.33, 1.34 and 0.92 deg (seeds 1, 2, 3). Handoff (start of the arm stage) at 55.2, 52.9 and 52.5 s; sim truth at 50.5, 49.0 and 49.3 s. The start error (true start minus the designed spawn) is 0.001 mm in every run.

Definitions:
- Parking error: the sim truth of the base at the handoff, against the stance the pipeline's stance selection drew (task["stance_selection"]["chosen"]), not against TASK_CFG's stance (those differ: seed 2 chose xy 0.890, 1.127 against TASK_CFG 0.765, 1.085).
- Grasp offset: NOT the pad-to-beaker offset (the pipeline does not log the pad pose). It is the beaker's centre relative to the base at the CLOSE event, in the base frame (x forward, y left), from episode_log.csv. Use it as a geometry check only; a real grasp offset needs the pad pose logged at CLOSE.
- Place offset: the success check's beaker-base offset in the hotplate top frame (src/oracle.py, "a_xy_in_footprint"), which is the pipeline's own check (allowed half extent 6.5 cm).
- Safety-filter stops: contiguous runs of HOLD in the filter's recording (status HOLD, data/safety_filter/plugin_runs/run_*.npz); the HOLD tick count is in brackets. KONG_PUSH ticks were not counted in the table.

## Not done / open

1. Arm targets on the estimate: the manipulation module reads the base yaw from the world model (src/mpvi_modules.py:246), and the world model returns the estimate when base_pose_source is "localizer" (src/world_model.py:439-440, 488-489). I have not traced every base-pose read of the manipulation, so the claim "the arm targets come from the estimate" is NOT verified. The place offsets of the localizer and sim-truth runs agree within 0.1 to 0.3 cm for seeds 2 and 3 but differ by 0.9 cm for seed 1, so they do not settle it. The cause of the seed 1 gap is not traced. Next step: log the base pose the manipulation reads at each target, next to the true base pose.
2. Object poses in the pipeline come from the world model's sim-truth object poses (src/world_model.py, the stand-in), not from perception. That is the pipeline's existing design, not part of stage 6.
3. Pad-to-beaker grasp offset: not logged (see Definitions).
4. Harsh odometry, the kidnap run and the NAV-8/9 studies were not repeated with the pipeline.
5. The launchers on this branch do not pin the math threads (the pins are on camera-head, commit 2b198d1). These six runs were pinned by hand (OPENBLAS/OMP/MKL_NUM_THREADS=1 on the command line, see data/nav10/queue_pipeline.sh). The navigation branch needs the pins before its next results are compared with a baseline.
6. The stage 6 harness now prints and saves chosen_stance; the earlier runs (before commit 4f32cfd) do not have it.

## Files

- Harness: experiments/localizer_remembered_staging.py --pipeline --level realistic --seed S [--sim-truth] --out data/nav10/pipeline/<name> (commits 76bab88 and 4f32cfd).
- Queue: data/nav10/queue_pipeline.sh; logs data/logs/nav10/pipeline_*.log; queue output data/logs/nav10/queue_pipeline_*.txt.
- Outputs: data/nav10/pipeline/{loc,simtruth}_realistic_s{1,2,3}/ (summary.json, episode_log.csv, truth_log.npz, runtime_log.npz, events.json, meta.json, search/).
- Table: data/nav10/aggregate_pipeline.py (run with .venv/bin/python).
