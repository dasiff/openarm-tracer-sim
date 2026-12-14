# Stance no-peeking, step 1: records and guard (2026-12-13, 04:35 UTC)

Branch stance-nopeeking (worktree ot-stance-nopeeking, from main d6be8bb). Plan: `docs/reports/20261211_1558_stance_nopeeking_plan.md` (branch shabbat-reports), step 1 of 9.
No behaviour change. No simulation run; only the static guard test and py_compile.

## What changed

| Item | Where | Change |
|---|---|---|
| KNOWN_STANDIN port | experiments/four_doors_guard_test.py | Ported the stand-in mechanism from nav-nopeeking: STANDIN_CALLS, STANDIN_HOME, KNOWN_STANDIN, scan_standin, scan_standin_all, --print-standin, and the checks in main(). Entries are the counts found on this branch (13 calls in 11 modules). cat_demo, replay, viewer_layout (base_yaw), and the nav-side control_loop entry (simulated_drive_velocity) were not ported as entries: control_loop has no such call on this branch, and the name stays in STANDIN_CALLS. |
| stance_checks.py:83 | same | Listed in KNOWN_UNSCANNED (new dict, labelled STAND-IN, OPEN). The scan sees only literal lookup names, so the entry is checked by hand: the test fails if no variable-name `.body()` call is at that line. |
| U1 label | same, KNOWN_OPEN bench_stance | "U1 TESTS ONLY": the segmentation render (robot_silhouettes, via camera_poses) is reached only through StanceContext, built only by experiments (make_context). Relabelled, not rerouted. |
| U2 label | same, KNOWN_OPEN task_points | "U2 TESTS ONLY": task_points() has no src caller. Relabelled, not moved. |
| SCRATCH labels | same, LABELS stance_checks | :278 and :280 no longer call the hotplate a MAP fixture (M290). Category stays SCRATCH. |
| World collision labels | same, LABELS world_collision | :65 and :75 text updated. The three :103 ROBOT MODEL labels were removed (their read went with robot_group_points). |
| KNOWN_OPEN counts | same | stance_passes (1) and world_collision (7) entries removed. Total open reads 100 to 92. |
| scratch_state.py:9 docstring | src/scratch_state.py | The hotplate is not a map fixture (M290). It has no free joint, so it keeps the scene-file pose as a stand-in until its world-model entry is used (plan S2, S7). Also fixed the module name (src/lab_map.py does not exist; src/localization_map.py does). |
| U3 dead code | src/stance_select.py:40-41 | Removed the imports of ArmPoses, classify, evaluate_cell, bench_boxes, boxes_from_world. Nothing in the file used them. |
| U3 dead code | src/stance_passes.py | Deleted evaluate_cell (the read at line 92), and pose_clearance (its only caller; it called robot_group_points). Removed the imports this made unused (mujoco, solve_ik, batch_fk, make_constraint, bin_center, check_boxes, robot_group_points). |
| U3 dead code | src/world_collision.py | Deleted robot_group_points and bench_boxes. Module docstring updated (it described the deleted function). |

Note: the plan (and the task text) says "world_collision.py evaluate_cell". evaluate_cell is in src/stance_passes.py; it was deleted there.

## Proof of no users (U3)

Grep over src/, experiments/, tools/ and legacy/ (all *.py, excluding .venv and deps) before deleting:

- evaluate_cell: only its definition and the stance_select.py:40 import. Its own caller, none.
- pose_clearance: only evaluate_cell.
- bench_boxes: only its definition and the stance_select.py:41 import (docs only otherwise).
- robot_group_points: only pose_clearance (stance_passes.py), which is deleted with it; no caller in experiments/tools/legacy.
- ArmPoses, classify, boxes_from_world (stance_select imports): no other src or experiments user.

Nothing outside legacy/ was left in use by any deleted item. legacy/ had no reference.

## Guard result

- `MUJOCO_GL=egl python experiments/four_doors_guard_test.py` exit 0 (PASS both checks).
- Open reads 100 to 92 (stance_passes 1 and world_collision 7 gone). Labelled ROBOT MODEL 103 to 100.
- Stand-in calls: 13 in 11 modules, all listed, counts match.
- KNOWN_UNSCANNED: stance_checks.py:83, confirmed present; line 84 negative case checked by hand.
- py_compile OK on all changed .py files; `import src.stance_select, src.stance_passes, src.world_collision, src.scratch_state` OK.

## Not done

- Steps 2 to 9 of the plan (S6, S5, S4, S10, U5, S1, S2/S3/S7/S14, S8/S9/S11/S12, S13, perception). Not started.
- Stance baselines (stance_select_pipeline_test, edge_sampling_test) were not run: they need the simulator, and this step changes no executed path (dead code and unused imports only).
- design_plan.md: no status marker names this step (its only no-peeking text is section 18.5, M484). No change there.
- No decision row added: this step needs none.

## Needs a decision (David)

Dead helpers that are now unused but were not on the list. Options, none chosen:

- (a) Delete now: src/stance_passes.py ArmPoses, classify, soft_clearance, pose_targets, to_torso (the module then has no caller at all); src/world_collision.py boxes_from_world, check_boxes, box_signed_distance, _local_vertices, _hull_surface, BODY_GROUPS, SURFACE_SUBDIV (the module then has no caller at all). Removing the whole two modules is the same decision.
- (b) Keep them until stance plan step 5 (the world from the pipeline) decides whether the two-pass verdict and the world-model clearance are wanted again (M271 to M274 describe them as the stage 3 design).

Also a choice: the scan cannot see variable-name lookups. Option (a) teach the scanner about `.body(<variable>)` (adds reads in other modules, needs labels) or (b) keep the hand list as now (KNOWN_UNSCANNED). Chosen: (b), for this step.
