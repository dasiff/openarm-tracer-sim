# Plain words: approach set, furniture tally, exact replay, bit-identical, Oct 20 recording, velocity limits (2026-12-14)

Written for: David. Item 4c of the Dec 14 run. Read-only: built only from the existing reports (each statement cites its file). No code, no sim run. Branch p4c-explain, worktree ot-p4c.

Short file names below are in docs/reports/ unless a path is given. "LC" = 20261213_1205_look_coverage.md, "RT" = 20261213_1352_replay_tolerance.md.

---

## Part 1. Look-coverage study (LC)

### Approach set

**In one sentence:** the approach set is the list of candidate base spots (places the robot base could stop before the reach) that the study checks, one camera view from each.

- It is all 5,111 candidate base spots from the candidate lists, across the 30 layouts, plus the spawn pose. Not only the spots that passed the full check, because most candidate lists do not record the check (LC, "Decisions for David", item 3).
- The study does not say that the approach set is the right set. Whether to use all candidates or only full-check passers is an open choice for David (LC, same item; 20261213_2248_overnight_summary.md, item 13).

**How the numbers come out (as the report states it):**

- Each spot is one base position. At each, the camera's pan and tilt (the neck joints, set by set_neck in the study) are swept: pan -90 to +90 deg in 15 deg steps, and tilt over the range in the brief (10 deg up to 65 deg down) (LC, "PROVISIONAL values"; LC, "Status").
- The bench is split into cells: 2 cm fine cells (220 x 80 = 17,600) and 10 cm coarse cells (44 x 16 = 704 per layout). The camera's view is sampled on a 33 x 19 ray grid (627 rays per pose) (LC, "Headline numbers" and "PROVISIONAL values").
- The report gives the inputs above but does not state the cell-hit rule in one sentence. The rule is in experiments/look_coverage.py (not read for this report).

**What the numbers mean:**

- "Approach coverage, mean per candidate" 85.9 %: for one candidate spot, on average, this share of the bench is in view somewhere in the neck sweep (LC, headline table). The report does not say which cell grid this figure uses.
- "Approach coverage, union per layout" 95.1 % to 99.1 % (mean 96.6 %): for one layout, the share of coarse cells seen from at least one of that layout's candidates. The never-seen count is 654 of 21,120 coarse cells, which is 30 layouts x 704 (LC, "Blind areas").
- "Spawn bench coverage" 3.05 %: from the one spawn pose, 537 of 17,600 fine cells are in view (LC, headline table). The bench is out of the lens except at |pan| > 90 deg (LC, "Blind areas", Spawn).

**Not done:**

- The approach set was not narrowed to full-check passers (LC, Decisions item 3).
- The spawn is a single pose for all layouts, so "30 spawn points" is one pose (LC, Decisions item 2).

---

### Furniture tally

**In one sentence:** a furniture tally would count which specific piece of furniture (by its geom ID in the simulator) blocks the camera's rays in the band in front of the bench, so the blocker can be named.

- The study splits the never-seen approach cells by what blocks them: 599 "other furniture" (not the robot, beaker or hotplate), 44 left arm, 8 torso or pedestal, 3 right arm, 0 from the pan or tilt limits (LC, "Blind areas", approach points).
- The "other furniture" cells sit in one band in front of the bench on the approach side. The band moves with the layout (LC, "Blind areas").
- The geom identity of these blockers was not recorded, so the furniture is not named. This is marked as an open item (LC, "Blind areas" and "Open items").

**Not done:** the tally itself. It needs a short sim run, so the report marks it for approval (LC, "Decisions for David" item 4 and "Open items"). The 2026-12-13 overnight summary says "needs a run" (20261213_2248_overnight_summary.md, line 105); the 2026-12-14 final report lists it as a decision (20261214_0235_overnight_final.md, line 262).

---

## Part 2. Replay items

### Replay (general)

**In one sentence:** a replay re-runs a recorded live run from its recorded commands and checks that the re-run matches the live run.

- A replay replays recorded commands (the commanded targets at each physics step), not the policy's decisions. An operator's choice is already in the recording (20261027_1355_demo_review_panel_arm_measurement_bridge.md, "(d)"; 20261020_1958_postprocess_grounding_built.md, "Replay note").

### Exact replay

**In one sentence:** an exact replay is one with no tolerance: every checked value must match the live run exactly.

- The replay code has two modes. Exact mode is used for truth recordings (recordings made from the simulator's true state). Tolerance mode is used for localizer recordings (where the robot's pose comes from its estimate). Exact mode is the same code path as before (RT, section 3).
- The checks print "the replay is bit-identical", with a tick count and "mismatch None" (RT, section 5).
- The reports do not list the exact fields the exact check compares. The 2026-11-25 reports list what the diagnostic dump records: time, qpos, qvel, act, warm start, ctrl, plus the held-mass value (20261125_1458_replay_fix_and_m226.md, "Dump"). Confirm the field list in src/replay.py before quoting it.

### Bit-identical, and where the wording is too strong or ambiguous

**In one sentence:** "bit-identical" means every compared number is equal to the last bit, so no rounding difference at all.

The word is used for four different things. Only the first is a replay claim.

1. **Replay claim (exact mode).** Correct for the truth tests: nav_pipeline_follow_test (21,566 ticks) and mpvi_pipeline_test (15,175 ticks) (RT, section 5).
2. **Too strong (tolerance mode).** nav_pipeline_follow_localizer_test prints "the replay is bit-identical 22889 ticks" but ran in tolerance mode. The gap is real: arms 2.32e-3 rad, objects 1.14e-3 m. The label is now untrue for localizer runs, and the test file cannot change under the rules, so the wording is a decision for David (RT, section 5 and section 6 items 5 and 7). The report's own status line ("the exact replays are bit-identical") is accurate.
3. **Different meaning: "byte-identical".** The overnight reports say item 14 is "byte-identical" (20261213_2248_overnight_summary.md, line 23). That means the output files (manual CSV, ssp and edge outputs) of commit c85df69 match main's byte for byte, checked by the coordinator (RT, section 5). It says nothing about replays. RT section 1 uses "byte-identical" for truth-pose runs, which is a third sense. The words are easy to mix up.
4. **Different meaning: "exact" for a save and restore.** 20261109_1450_full_state_replay.md saves a whole simulation state per stance check and reports "round trip exact". That means the save and restore of the state is exact, not that the check was reproduced. The replay of row 17 did not reproduce ("reproduced: no"); row 24 matched on ok and failed but not on reason, point or ik. Read "exact" there as "the saved state restores exactly", not "the replay matches".

### The Oct 20 recording

**In one sentence:** the Oct 20 recording is the first full MPVI pipeline run's saved recording, kept in data/mpvi_run/ (git-ignored).

- It was made on 2026-10-20 by experiments/mpvi_pipeline_test.py. At the time it replayed bit-identically: 11,170 ticks, 75.9 s of simulated time (20261020_1356_mpvi_skeleton_runs.md, opening paragraph).
- **Status: it cannot be replayed by the current code.** The model build fails with "Camera 'eagle_cam': parent body 'neck_wrist_camera' not found", because the neck was removed after 2026-10-20 (RT, section 2).
- A 2026-10-22 report says that after a model change, old recordings "cannot be replayed", and lists data/mpvi_run among the recordings handled in that step (20261022_1621_fixed_camera_step1.md, line 46). That report does not say whether the Oct 20 folder was regenerated, so the 2026-12-13 finding (below) is the latest status.
- Its folder is on the 2026-12-12 sweep list of "old one-off runs" (20261212_0300_docs_sweep_dead_files.md). Nothing was deleted; the sweep says it is for David to decide.
- **Open decision (RT, section 6 item 6): DROPPED 2026-12-15** (David, Dec 14 evening; M778): not regenerated, not used. The truth replay check uses a fresh recording, not this one.
- A separate caution from the same time: the recorder does not clear old chunk files in a kept folder, so a shorter run after a longer one "mismatches" at the first stale tick (20261020_1356_mpvi_skeleton_runs.md, item 3).

### The velocity-limit question

The words "velocity limit" mean two different things in these reports. The overnight reports do not say which one item 14 means.

**(a) The solver's joint limit (the arm controller).** mink limits each arm joint to 0.5 rad/s (20261105_0900_sag_in_solver_offline.md, line 8). In 20261029_quintic_continuity_experiment.md, the within-OVER event at tick 11,661 is this limit releasing inside the solver. The open question is the setting MINK_CFG["uniform_speed_scaling"] (default False), which would scale the whole joint velocity instead of holding one joint at the limit. The report says changing it is a design decision that needs David's approval before any test (20261029_quintic_continuity_experiment.md, line 128). A 2026-11-01 diagnosis found velocity limiting is not a primary cause of the bounce (20261101_bounce_diagnosis.md, "Rank 4").

**(b) The replay check's own comparison (item 14).** RT section 6 item 4: "Velocities and the rest of the state are not compared in tolerance mode. Add a limit, or leave them out?" This is about the check, not the solver. The overnight summaries (20261213_2248_overnight_summary.md, line 126; 20261214_0235_overnight_final.md, line 265) list "velocity limits" among item 14's decisions without saying which. Read it as (b) unless David says otherwise, and tell the overnight-summary writer.

---

## Needs a decision (not chosen)

1. Look coverage: whether the approach set is all candidates or full-check passers (LC, item 3).
2. Look coverage: whether the "other furniture" blockers should be named, which needs a sim tally run (LC, item 4).
3. Replay: the tolerance factor (10 x one recording's gap), the object limit (11.4 mm against a 6 mm placing check), and whether localizer replays should be made bit-exact instead (RT, section 6 items 1 to 3).
4. Replay: the wording of "the replay is bit-identical" for tolerance-mode runs (RT, section 6 items 5 and 7).
5. Replay: whether to compare velocities in tolerance mode (RT, section 6 item 4).
6. Oct 20 recording: regenerate or retire (RT, section 6 item 6). DROPPED 2026-12-15 (David, Dec 14 evening, item 11; M778).
7. Solver: whether to change MINK_CFG uniform_speed_scaling (20261029_quintic_continuity_experiment.md, line 128).

## Not verified for this report

- The exact fields the exact-replay check compares (src/replay.py, not read).
- The cell-hit rule of the coverage study (experiments/look_coverage.py, not read).
