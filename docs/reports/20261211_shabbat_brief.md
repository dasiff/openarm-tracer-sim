# Shabbat run brief (David, 2026-12-11), verbatim copy for resumption

Running log: docs/reports/20261211_shabbat_run.md

## Answers to today's questions (do after Step 0, before Job 1; commit on main so Job 1's merge includes them)
A. sequential_push frozen cases hand_vs_box_link7 and hand_link7_vs_box_converges: re-freeze them as they come out now with
   the neck, ONLY if both still pass every behavior check in the test (push converges, no collision, same resolver path). Comment in the
   test why, decisions row. If a behavior check fails, do not re-freeze; list it under "Needs a decision".
B. Stance sampler clock seeds (edge_sampling.py x2, stance_sampling.py x1): when no seed is given, use the same constant as M545 (20261211)
   with a fresh generator, not the clock. Targeted tests; if a result changes, report old vs new, do not edit expectations.
C. Delete the stray empty file "3.3" in the repo root.
D. Nav route tie: do NOT snap the start or move the spawn. Add as JOB 2d, on nav-nopeeking after 2b (the true-heading fix changes how the base
   moves): find out why the follower cannot hold the -45 deg route from the spawn. Rerun the follow test first with 2b in place. If the cause
   is a plain bug, fix it with targeted tests; if it needs a tuning or design change, list the options with pros and cons under "Needs a decision".

## Run rules
You are the run manager, from David. This run is fully unattended from now until Sunday morning: no deadline, no stops, no
questions. Anything that needs my decision goes under "Needs a decision" and you move on.

HOW TO WORK
- You plan, review and verify. Hand coding to subagents using the Haiku model (model: haiku), one at a time per worktree. Read every diff and
  run the targeted test yourself before committing.
- Memory: VM has 10 GB. Only ONE test or simulation process at a time, always through run_capped.sh: 4 GB per process; big tests alone at
  6 GB; 8 GB only if killed at 6. Coding may continue in another worktree while a test runs.
- Each job in its own worktree on its own branch. No merges into main. Never push (blocked). No package installs or downloads (blocked).
  Never change what a test checks. Algorithmic choices and model settings are David's.
- Running log: docs/reports/20261211_shabbat_run.md, updated after every step (done, next, commit ids, branch per job), so you can resume if
  your context is compacted. Each job writes its own report as it goes.
- If a job fails in a way you cannot fix within these rules, write what happened and go on to the next job.

STEP 0: Read docs/reports/20261211_overnight.md and every report from today (M540 explanation, safety-filter test changes, navigation follow
check, full_check run-to-run check, fixed seeds, speedup settings). Check nothing else is running. Note main's HEAD in the log.

JOB 1: full suite on the speedup branch. Branch suite-speedup (worktree ../openarm-tracer-sim-speedup). First merge main into suite-speedup
so today's test fixes are included. Run the full suite with the approved settings (6 GB caps for the big tests run alone, 0.5 GB start-up
headroom, lanes threshold 3.3 GB). Compare pass/fail with the Dec 11 baseline plus today's test changes; mark every failure "known" or "NEW".
Report total time before and after.

JOB 2: navigation no-peeking, first steps. Plan: docs/reports/20261211_1304_navigation_nopeeking_plan.md (commit 792937c, branch
navigation-localizer). New branch nav-nopeeking from main.
 2a. Plan step 1, no behavior change: extend four_doors_guard_test to catch reads through the world model's sim-truth stand-in and the
     true-heading helper (label them, do not fix them); fix the stale comments and docs the plan lists; log true values beside the
     estimated ones (T4/T5), labelled ORACLE.
 2b. D1, decided by David (N1): the simulated base always moves along its TRUE heading. The robot sends a body twist (forward speed, turn
     rate); the simulator side applies it to the true body. Then rerun pipeline_pick_place_run seeds 1-3 and re-measure the NAV-12
     parking numbers in localizer mode; report old vs new.
 2c. D6 quick check (N4, decided: keep the stance search before the turn): run one moved layout with the remembered start and with the
     true start; confirm the chosen stance and check results are identical. If not, report the difference.
 (2d = answer D above.)
 Record these decisions (do not build them now) in the plan report as "Decided Dec 11" and as decisions rows: N2 plan routes from the stored
 lab map plus furniture seen (world model), plus a lidar near-field stop as the safety layer; full lidar furniture detection waits for
 perception. N3 simulated tilt sensor (IMU) with small noise for the lean check. N5 viewer shows estimate as the robot and truth as a faint
 outline. N6 uncertain pose: widen safety margins by the uncertainty; past a limit, stop and look around to relocalize. N7 start turn and
 relocalization: turn in place only, no forward driving until the estimate is confident. N8 keep truth-pinned tests; add localizer
 versions once the follower accepts the estimate.

JOB 3: stance commit rule measurement (calculation only, except the timing sample in step 4). Purpose: numbers for the rule David decided:
lock in the stance at whichever comes first: (1) beaker and hotplate known to within 2 cm, (2) distinct good stances still reachable without
a big maneuver drop to a minimum, (3) a last-call distance that leaves time for the exact checks. Measure (2) and (3); choose no final numbers;
show what each candidate would mean. New branch commit-rule-measure from main; script experiments/commit_rule_measure.py. The analysis may use
true object positions (a measurement, not robot code); say so.
 1. "Reachable without a big maneuver": forward only (no reversing), no turn sharper than the navigation planner's normal approaches, the
    usual clearance from bench and furniture; a small heading correction at the stance is allowed, as normal approaches do. First
    measure from the planner's own approach paths what "normal" turn sharpness and final heading correction are; report the numbers used.
 2. "Good stance": passes all the stance score's hard rules, score within 10% of the layout's best. "Distinct": within 5 cm and 10 degrees
    counts as one; also report 3 cm/5 deg and 10 cm/15 deg.
 3. For every layout where the optimizer finds a stance: along the planner's normal approach to the chosen stance, at 3.0, 2.5, 2.0,
    1.5, 1.25, 1.0, 0.75, 0.5, 0.25 m from it, count distinct good stances still reachable without a big maneuver. Report count vs
    distance (median, 10th percentile, worst) and where the count first drops to 3, 2 and 1, per layout and summarized. Note layouts where
    it is 1 from the start.
 4. Timing: (a) drive-in speed and stopping distance from navigation's settings, checked against recorded approach runs if available; (b)
    time the exact checks (full check plus trial run) on 10 sample stances, one at a time. Give the implied last-call distance: speed x
    check time + stopping distance, and with a 1.5 safety factor.
 5. One chart: open-option count vs distance, last-call distance marked.
 Report: docs/reports/<timestamp>_commit_rule_measure.md.

JOB 4: 30-layout rerun on the new camera. Same layout file and settings as the Dec 3 run (data/layouts30/layouts30_seed20261203.json; report
docs/reports/20261203_2302_layouts30_batch.md), on current main with the neck, using the same batch runner. Compare outcome labels layout by
layout with Dec 3 and summarize what changed and why.

JOB 5: stance optimizer round with the cheap twins and the missed-stance check. Find its spec and any earlier result (docs/reports after
20261210_0033_stance_optimizer_m532.md, progress.md). Run it on current main; if an earlier result exists, compare.

JOB 6: lens 100 vs 110 degrees with the robot's own arms blocking the view (neck_chain6 grid, queued Dec 8). Find its spec; if a result
already exists, skip and say where it is; otherwise run it.

JOB 7: navigation follow-up Parts A and C, as specified in the navigation session's overnight plan (progress.md on
navigation-localizer): A read-only arm base-pose trace; C measure the safety filter's reported uncertainty against sim truth, kinematic, 20
seeds per case, no physics stepping, no src/ change.

JOB 8: status sweep, read-only. For each item, find in git log, docs/reports, progress.md and the decisions log whether it is done,
partly done or not done, with the commit or report that shows it: self-orientation fix (stage 5); navigation clearance fixes (Dec 4:
margin from loose furniture, clearance watch includes movable objects, stools); angle-units sweep; lidar baseline-probability floor (Dec 8) in
the build; generator state saved per check group; place-window speedup and per-base-spot pedestal (Dec 4); calc-only camera and pedestal study
(Dec 4-6); safety filter speed-up (Nov 15); resolver refactor to a callable; gripper "did not stop within 5 s" fixes (Dec 1: P1 pause, P3
4 s wait, P4 relax end); braking items deferred Nov 18; view-consistency mismatch; shapes rebuild tool mismatch; filter test d;
ghost-arm video rendering speed-up (Nov 16). One table.

JOB 9: stance-side no-peeking plan, read-only, same format as docs/reports/20261211_1304_navigation_nopeeking_plan.md. Scope: stance
checks, full check (including full_check.py:402, the hotplate position in the cache key), staging, stance_twins (KNOWN_OPEN reads), clearance
maps outside navigation. Start from docs/reports/20261208_1624_nopeeking_handoff.md. For each read: file:line, affects the robot or
display/test only, what it should read instead, size, tests affected, risk; a suggested order; design choices listed with pros and cons
under "Needs a decision", not chosen.

JOB 10: stance score vs exact checks, calculation only, after Job 4. Score every stance considered in the 30-layout records with the current
stance score rules and compare with the exact-check results. List the disagreements both ways (score passes / exact fails, and score rejects /
exact passes), grouped by cause.

JOB 11: navigation no-peeking steps 3-5, on branch nav-nopeeking after Job 2, using David's Dec 11 decisions: step 3 (D4) the route planner's
map from the lab map plus the world model's furniture entries (N2); step 4 (D5) the route follower runs on the estimate; during the start
turn and relocalization it turns in place only, no forward driving until the estimate is confident (N7); step 5 (D3) a simulated tilt
sensor with small noise for the lean check (N3); add localizer versions of the key follow tests, keep the pinned ones (N8). Any new number
(confidence threshold, sensor noise): pick a provisional value, label it PROVISIONAL in code and the decisions log, list it under "Needs a
decision". Targeted tests only; do not merge.

JOB 12: read-only diagnoses on current main, one episode at a time: (a) hand tracking error at place in the neck episode (77.8 / 62.7 mm):
cause; (b) grip creep (2 N grip, beaker creeping about 15 mm/s with the hand still): does it still happen, measured; (c) gripper "did not
stop within 5 s": are the Dec 1 fixes built, and does it still reproduce. Change nothing.

JOB 13 (last): perception stand-in build. Designed Dec 8 with David; the design is below. It is not in the repo yet, so first write it into
docs/design_plan.md as a new section marked "starting numbers PROVISIONAL, David to review". New branch perception-standin from main.
Purpose: the robot stops reading object positions from the simulator. A fake detector sees only what the eagle camera sees, with realistic
errors, and feeds the world model.
1. Fake detector. It is a simulated sensor: internally it may use sim truth, as any simulated sensor does, but it outputs only what a real
   detector would.
   - A detection is a 2D box built from the object's VISIBLE pixels in the left-lens image (segmentation render). Hidden parts do not
     count; an object with too few visible pixels is missed.
   - Errors: a steady offset that depends on the viewpoint (same view, same bias) plus a small per-frame wobble, both scaled to the
     object's size; glass objects get 1.5x the error; extra blur error while the camera or the base is moving.
   - No false alarms.
   - About 5 detections per second, each 0.15 s late.
2. 3D locator: a ray from the camera through the box to the known bench surface (objects sit on the bench) gives the position, with an
   uncertainty from the box error and the viewing angle.
3. World-model fusion:
   - Sightings from similar viewpoints count once (looking again from the same angle does not make it more certain); the uncertainty has
     a floor until the object is seen from a new angle.
   - A sighting matches a known object if it falls inside that object's uncertainty zone.
   - A new object is tentative until seen 3 times, then confirmed.
   - An object counts as moved only if its old spot is seen empty 5 times AND there is an unclaimed sighting elsewhere.
   - An object in the gripper is tracked from the gripper's position (arm kinematics), not from the camera.
4. Wiring: the sim-truth source stays the default; a switch selects the perception source. With the switch off nothing changes (prove it:
   targeted tests give identical results).
5. Every number above, and every number you add (offset and wobble sizes, the visible-pixel threshold for a miss, blur factor, matching
   zone, what counts as a similar viewpoint), lives in ONE config block, each marked PROVISIONAL. Look first for the Dec 8 numbers in
   progress.md, the decisions log and docs/reports; otherwise pick reasonable values and list them under "Needs a decision".
6. Tests: unit tests for the detector, the locator and each fusion rule; then one default episode with the switch ON: does pick-and-place
   still succeed, and how far are the world model's positions from the truth over time (one chart). Targeted tests only; do not merge.

FINAL CHAT MESSAGE in the chat itself when every job is done or given up (a short note after a commit does not count): short plain summary
first (per job: done or not, the headline result, what needs my decision), then ALL technical info in ONE block at the very end (branch and
commit ids per job, report paths, test tables, key numbers).

## DOCUMENTATION (applies to every job, plus one final job)
- Each job updates the docs for what IT changes, on its own branch: README (how to run it, new switches and settings), docs/design_plan.md
  (the affected section), docs/progress.md, and decisions rows. A job is not done until its docs are.

JOB 14 (last): documentation sweep, on a new branch docs-update from main. Keep "how the robot works" clean and separate from experiments.
1. Inventory every file and folder (skip .git and git-ignored files): what it is (docstring, git log, what imports or runs it) and whether
   any doc mentions it. Keep this as your working notes, not a doc.
2. README: how the robot works and how to use it, nothing else. The main modules (world model, localizer and navigation, stance
   selection, safety filter, control loop, the MPVI pipeline) and how they connect, in a short overview with one simple diagram; setup;
   running an episode; viewer and replay; running the tests (run_capped.sh, memory caps, the lanes runner on suite-speedup, known
   failures and why); the .claude settings (push and installs denied for unattended runs); pointers to the docs below. No experiments.
3. docs/repo_map.md: the robot's code and tools only (src/, tests, scripts, assets, data), folder by folder, one line per important
   file. No experiments.
4. docs/experiments_index.md: experiments grouped by topic (stance, navigation, safety filter, neck and camera, grasp, pipeline). One line
   each, with the report it produced, ONLY for experiments that are still imported, run by a test, or produced a report. Everything else
   is counted, not listed ("N one-off scripts; see git history").
5. docs/design_plan.md and docs/progress.md: up to date with the neck (camera, lens 100 deg provisional, collision box, never-close pairs
   377, left shoulder 16.7 mm from the bracket plate at the resting pose); NAV-12 and the localizer; the Dec 11 decisions (navigation
   N1-N8, stance commit rule, fixed seeds for reach/IK checks and stance samplers, M540 and safety-filter test changes, reach_map_restamp
   known-failing).
6. Possibly dead files: list files that nothing imports, runs or mentions, and old data or result folders that look superseded, under
   "Needs a decision" with your reason for each. Do NOT delete, move or rename anything.
7. Write docs/reports/<timestamp>_weekend_summary.md: one page, plain language, what each branch from this run contains and what is waiting
   for David.
