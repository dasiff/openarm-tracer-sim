# Overnight build report: step 1 merged, Gate 1 FAIL, chain stopped

Date: 2026-12-20. Branch `overnight-locator-fix` (head `ee0dbb86`). Nothing pushed.

## Summary in plain words

The overnight job was to build four steps of a plan for a robot that picks up a beaker. Each step had a pass/fail check called a gate. The steps were meant to run one after another, and the run was to stop at the first failed gate.

The robot finds the beaker with its camera, and the software works out where the beaker is. Step 1 improved that software. It was built in four parts, each checked by a separate reviewer and by tests. All four parts are merged, and all the targeted tests pass.

Gate 1 checks two things: the beaker's estimated position must be close to the true position (middle error at most 15 mm), and the robot must pick the beaker up in at least 2 of 3 test runs. Gate 1 failed on the first condition, and the run stopped.

Two of the three runs picked the beaker up, with small position errors (median 3.5 mm and 11.9 mm). In the third run (seed 3) the pick failed. A safety filter, the software that holds the arm when its path would hit something, paused the arm. The arm then stalled, and the robot went on to place the beaker with an empty hand. The beaker was knocked off the bench and fell to the floor. The very large error in that run (821 mm) comes from the beaker lying on the floor, while the software still reported its old position. Before the pick, the estimated position was 8.8 mm off.

Because Gate 1 failed, steps 2, 3 and 4 were not built, and the full test suite was not run. The stance-search setting stays at its default (`oracle`). Eight decisions for David are listed below; the first three matter most.

## Status

| Item | Status | Notes |
|---|---|---|
| Run start state | Recorded | `docs/reports/20261220_0305_overnight_start_state.md` |
| Step 1: locator fix, four parts merged | Done and verified | Head `ee0dbb86` |
| Step 1 targeted tests | All exit 0 | `four_doors_guard_test` exits 1 on main too (pre-existing, same 2 failed checks) |
| GATE 1 (perception on, seeds 1 to 3) | FAIL | Pooled median 821.01 mm (limit 15 mm); picks 2 of 3 (needed 2) |
| Step 2: look routine, knowledge-base uncertainty, survey (GATE 2) | Not built | Chain stopped at Gate 1 |
| Step 3: stance area, measured only (GATE 3) | Not built | Chain stopped at Gate 1 |
| Step 4: search list (GATE 4) | Not built | Chain stopped at Gate 1 |
| Full test suite | Not run | Only at the end of the chain |
| Stance-search source | Stays `oracle` | Not flipped to `world_model` |
| Push | None | Nothing pushed |

## Run start state

Details are in `docs/reports/20261220_0305_overnight_start_state.md`.

- Memory before cleanup (snapshot in the start-state file): 7.55 GB available (free 4.6 GB, swap 966 MB used). After: 7.61 GB available. At the very end of the run: 7.8 GB available (5.5 GB free). An earlier live reading in the session showed lower figures (about 3.7 GB available) while another session's tests were starting; the file's snapshot is the recorded one.
- The brief's condition of at least 9 GB free cannot hold on this 9.4 GB VM. MemAvailable is the usable number. Jobs ran one at a time within the run_capped caps.
- At the end: 5.5 GB free, 7.8 GB available.
- Stopped at the start: leftover jobs from the Dec 14 queue (a waiting command_bridge_test job and its daemons). All six processes exited on SIGTERM; no SIGKILL needed.
- Left running: another live session's safety-filter tests (safety_filter_shapes_test, safety_filter_sequential_push_test, safety_filter_touch_test). They belong to that session and were not touched.

## Step 1: locator fix

Step 1 was built as four parts on their own branches, each checked by a separate verifier agent, then merged into `overnight-locator-fix` (head `ee0dbb86`).

**1a. Pre-drive ghost and calibration** (`a2c973b1`)
- Problem: a camera picture was taken before the robot was placed in the scene, and it showed the beaker in a wrong spot (a "ghost").
- Fix: drop any picture whose camera was more than 1.0 m from the believed camera position (`frame_pose_gate_m`, decision row M900, PROVISIONAL).
- Occlusion term: `occlusion_coef` 0.577 (decision row M901, PROVISIONAL). This is the allowance for the beaker being partly hidden from the camera.
- Coverage (the share of cases where the true position falls inside the stated uncertainty): 95.7% overall to 98.3% overall, and 90.8% to 99.3% in the weakest cell.
- Caveat: these numbers are in-sample (measured on the same data used to set the value), not on held-out data.
- Caveat: the median stated uncertainty (sigma) rose by +0.85% overall and by +13% in the 0.6 to 1.0 m cell, so the stated uncertainty is now somewhat wide.

**1b. Known kinds** (`6d0d4397`)
- Hotplate noise uses the beaker's values without the glass term (decision row M920).
- Fusion is now done per object kind.
- `hotplate_from_perception` default is False (M923). The hotplate is logged only.
- `fixed_kinds` includes the hotplate (M922).
- Not done: loose furniture and test objects. The object catalogue has only beaker, hotplate and bench_top. Their heights need a decision (M924).

**1d. Depth locator for unknown objects** (`1396c085`)
- Pure numpy. Decision rows M910 to M915.
- Built but not wired into `source.py`.
- Its stated uncertainty is a floor of its own. Its coverage of 100% means it is conservative, not accurate.

**1e. Pick gap log and stance source switch** (`7bd74710`)
- Pick gap log (M930).
- `STANCE_SEARCH_CFG` source: `oracle` or `world_model`, default `oracle` (M931).
- Knowledge-base stop (M932).

Caveats for step 1:
- Beaker values are not bit-identical to the old code. This cannot be reproduced from the repo.
- The stool object-entry path was tested only with a synthetic catalogue kind.
- `perception_frame_gate_test` was missing from `run_tests.sh`. It was added.

## Targeted tests on the merged branch

All exit 0: perception_frame_gate, locator, switch, no_peek, shared_source, grounding, kinds, fusion, depth_locator, pick_gap_log, stance_source_switch, detector. The detector test needed `MUJOCO_GL=egl` and populated `deps/` in the worktree (two runs).

`four_doors_guard_test` exits 1 on main too, with the same 2 failed checks. This is pre-existing and not caused by this work.

## GATE 1

Metric (PROVISIONAL): pooled median of `perception_log` error_m over confirmed rows up to PICK: CLOSE. PICK means the beaker rises 2 cm. Pass needs median at most 15 mm and at least 2 picks out of 3.

| Seed | Result | Pick (cm) | Median error | Max error | Rows |
|---|---|---|---|---|---|
| 1 | SUCCESS | yes (9.5 cm) | 3.5 mm | 50.4 mm | 167 |
| 2 | SUCCESS | yes (9.8 cm) | 11.9 mm | 43.4 mm | 130 |
| 3 | TIMEOUT | no | 821.0 mm | 828.8 mm | 1006 |
| Pooled | FAIL | 2 of 3 (ok) | 821.01 mm | | 1303 |

Seed 3 never closed, so all of its rows count in the metric.

Gate runs: `data/runs/gate1_s1_20261220_035546`, `gate1_s2_20261220_035546`, `gate1_s3_20261220_035546`. Logs: `data/logs/gate1_s{1,2,3}_20261220_035546.log`. Chain script: `experiments/overnight_gate1_chain.sh`.

### Why seed 3 failed

Diagnosis: `docs/reports/20261220_gate1_seed3_diagnosis.md` (with its "Verifier corrections" section, which takes precedence over the body).

In short:
- The 821 mm median is not a camera failure. The beaker estimate was 8.8 mm from the true position at the pick, and the median error up to 81 s is 8.78 mm.
- The pick failed in the safety filter. The filter paused the arm (HOLD) from 81.16 s. The DOWN move stalled at 83.65 s.
- The place step then ran with an empty hand (load 0.00 N). The empty hand bumped the beaker off the bench at about 88 to 91 s. The beaker's true height went from 0.988 m to 0.205 m.
- After the plan ended, the estimate stayed frozen at its old position, so the error grew to 0.82 m.
- The healthy run had the same stance, and the same raw arm commands up to 81.0 s. The two runs split in the filter status: the new run's first HOLD is at 81.16 s; the healthy run's first HOLD is at 81.32 s, with 3 HOLD ticks in total.
- Likely cause (inference, not tested): the filter reads the estimated beaker position as an obstacle. The step-1 changes moved the estimate from 3.9 mm to 8.8 mm off, which tipped the filter into the marginal case it was already close to.

## Decisions needed from David

1. Safety filter and the picked beaker: should the filter exempt the picked beaker from the arm-forearm check, or widen its tolerance by about one sigma (about 8 mm), as M864 did for link7 (wrist)? This is a design choice.
2. Place step after a failed pick: it should not run with an empty hand. Confirm the policy.
3. Gate 1 metric: is the pooled median over all confirmed rows up to PICK acceptable? Seed 3 never closed, so all its rows count.
4. M900 gate at 1.0 m: uses the true camera pose inside the stand-in, or waits for the robot to spawn in the episode runner. Which one?
5. `occlusion_coef` 0.577 was set in-sample. Confirm or hold out.
6. M924: heights for the loose kinds (furniture and test objects).
7. Whether to re-run Gate 1 after the filter decision.
8. Steps 2 to 4 still to build.

## PROVISIONAL values

| Value | Setting | Decision row |
|---|---|---|
| `frame_pose_gate_m` | 1.0 m | M900 |
| `occlusion_coef` | 0.577 | M901 |
| `box_bias_coef` | 0.25 | earlier |
| `DEPTH_LOCATOR_CFG` | central 50%; noise 0.01 m + 0.005 m/m; 30% radius uncertainty; 2.45 sd flag | M910 to M915 |
| Hotplate noise | beaker values without glass | M920 |
| `hotplate_from_perception` | False | M923 |
| `STANCE_SEARCH_CFG` source | `oracle` | M931 |
| Gate 1 thresholds | median at most 15 mm; at least 2 picks of 3 | brief |
| Gate 1 metric definition | as in the GATE 1 section | my definition |

## Branches (all local, nothing pushed)

- `overnight-locator-fix` at `ee0dbb86`, with the four step-1 branches merged in: `step1-a-ghost-calibration` (`a2c973b1`), `step1-b-known-kinds` (`6d0d4397`), `step1-d-depth-locator` (`1396c085`), `step1-e-gaplog-stancesource` (`7bd74710`).
- `design-stance-area-survey` at `0ba03ef3` (Task A, rows M866 to M893).

## Notes on the working tree

- `.venv` was appended to the main repo's `.git/info/exclude`. This is a local ignore only.
- `deps/` submodule directories in the worktrees were populated by copying files. They are untracked, and stray `.git` files were removed.
- Another live session's safety-filter tests were left running at start (see Run start state).
