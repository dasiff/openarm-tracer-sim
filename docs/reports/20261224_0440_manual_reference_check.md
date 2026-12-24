# Manual bench scenario on current main against the CURRENT reference (Part D1, read-only)

Written for: David (the reader decides whether the manual reference must be regenerated).

## Plain-language summary

I ran the manual bench scenario once on current main and compared it with the CURRENT reference `experiments/baselines/manual_reference_20261210_88c1281.csv`. **It does not match byte for byte.** Rows and sim times agree (84 rows each). The base position differs by at most 0.000005 mm and the joints by at most 0.24 degrees (left joint 3); the fingers by at most 0.003 mm. The comparison tool also says "environment changed, results not comparable", because the Python environment now has 53 more packages (the Dec 21 venv merge added torch and sentence-transformers).

I then checked three explanations:

1. **The environment change.** Not the cause. The reference commit 88c1281, run today in today's environment, reproduces the reference byte for byte.
2. **The clock fix (eef78c2f, Dec 23).** Not the cause. The commit before the fix and the fix itself give identical output to each other, and to current main. The manual scenario holds no object, so the held-mass ramp the fix touches is not involved.
3. **A decided change on Dec 18.** This is the cause. A bisect between the reference commit and the clock fix finds 29d13606 (Dec 18, row M865: the safety filter's push overshoot, 1 mm, decided by David on Dec 18) as the first commit after which the output differs. The manual scenario runs the safety filter on the arm commands, so a changed push amount changes the arm joints in the last decimals.

So the reference is out of date by a decided change, not by a fault. Nothing was regenerated (read-only task). Whether to regenerate the reference is David's decision (see the end).

## 1. The run

- Tree: `/home/vboxuser/projects/openarm-tracer-sim`, branch main, HEAD 4d0030b3 (the code is the same as e5ddbe1b for `src/`; later commits are docs and tests).
- Command (in tmux `d1_manual`): `CAP_GB=4 bash experiments/run_capped.sh data/logs/dec24/d1_manual_20261224_042436.log env CC_HEADLESS=1 bash experiments/cc_bench_scenarios.sh manual data/logs/dec24/d1_manual_20261224_042436.csv`. Exit 0, 26.8 s wall, peak RSS 3.39 GB.
- Compare: `python experiments/cc_bench_compare.py manual data/logs/dec24/d1_manual_20261224_042436.csv`, output in `data/logs/dec24/d1_compare_20261224.out`; exit code 4 (environment changed; the numbers below are "for information only" by the tool's rule).
- SHA-256 of the run: `3801b219e657fbfcfcd6fd617b8f2e43cc76c8a16ae8f8f09f92a516ee05604b`. SHA-256 of the reference: `f901347fbe4a7e1e0ed9dc689d26977f616a09f1f21df025cec0623c7296b5d9`.

Maximum absolute difference per column (84 rows each; max sim-time difference 0):

| column | max diff | at |
|---|---|---|
| base_x | 0.000004 mm | row 71, t = 8.60 s |
| base_y | 0.000005 mm | row 82, t = 9.70 s |
| base_yaw_deg | 0.000000 deg | row 71 |
| pedestal_m | 0.000001 mm | row 71 |
| left_joint1 | 0.018501 deg | row 79, t = 9.40 s |
| left_joint2 | 0.034309 deg | row 79 |
| left_joint3 | **0.241728 deg** | row 71, t = 8.60 s |
| left_joint4 | 0.000896 deg | row 83 |
| left_joint5, 6 | 0.000070, 0.000013 deg | row 83 |
| left_joint7 | 0.075851 deg | row 83, t = 9.80 s |
| right_joint1 to 7 | 0.000086 deg or less (each below 1e-4) | rows 75 to 83 |
| left_finger1, 2 | 0.003272, 0.002947 mm | row 83 |
| right_finger1, 2 | 0.000685, 0.000603 mm | row 80 |

Environment items that differ (all from `pip`): 53 more packages (count 67 to 120): torch 2.16.0, sentence-transformers 6.3.0, transformers 5.27.1, scikit-learn 1.10.0, the nvidia and cuda wheels and their helpers. numpy 2.2.6, mujoco 3.13.0, the BLAS build, the CPU count (8), the thread pins and the OS items are identical in both records.

## 2. Is it the environment, the clock fix, or something else?

Each run below: a clean scratch worktree of that commit (`deps/`, `assets/private` and `.venv` symlinked, never copied), through that tree's own `run_capped.sh` (CAP_GB=4), the same command as in section 1, in today's environment. Worktrees removed afterwards.

| commit | what it is | SHA-256 (first 8) | same as reference (f901347f)? |
|---|---|---|---|
| 88c1281 | the reference commit | f901347f | **yes** (so today's environment does not change the bytes) |
| e5d3ef90 (eef78c2f^) | the commit before the clock fix | 3801b219 | no |
| eef78c2f | the clock fix | 3801b219 | no (identical to the commit before it, and to current main) |
| main HEAD | today | 3801b219 | no |

The held-mass ramp (the thing eef78c2f fixes) is zero in this scenario: the keys drive the base, move the arms, the pedestal and the gripper, and no object is picked. Combined with the identical bytes before and after the fix, the clock fix cannot explain the difference.

**Bisect** (good = byte-identical to the reference; bad = anything else), `git bisect run` in a scratch worktree between 88c1281 and eef78c2f^ (tmux `d1_bisect`, log `data/logs/dec24/d1_bisect_run.log`, steps `data/logs/dec24/d1_bisect_steps.txt`):

| commit | SHA (first 8) |
|---|---|
| 5a3c12d2 | f901347f (good) |
| e308fa04 | f901347f (good) |
| 82842554 (Dec 20, "Step 2e-1: moved and lost by a clear look") | af65be5c (a third value, bad) |
| 7474d92f | f901347f (good) |
| 6d0d4397, 191358f1, ac510a54 | 3801b219 (bad) |
| 29d13606 (Dec 18) | 3801b219 (bad) |
| efc6ea76 (parent of 29d13606) | f901347f (good) |

**First bad commit: 29d13606**, Fri Dec 18 11:38 UTC, "WIP: M865 push overshoot (config RESOLVER push_overshoot_m 1 mm, PROVISIONAL)". Changed files: `src/safety_filter/config.py`, `src/safety_filter/kong_style.py` and tests. Row M865: David, 2026-12-18, "each push moves a pair this far past its required gap (1 mm)". This is a decided change and it is not marked byte-identical, so a changed manual output is expected.

An oddity, not explained: commit 82842554 (Dec 20, an ancestor of main, and a descendant of 29d13606) gave a third value (af65be5c), while the next commit the bisect tested (7474d92f, Dec 17, earlier) gave the reference value, and current main (which contains 82842554) gives 3801b219. So the output differed at that one commit and came back later; I did not investigate it. Because the output is not monotonic over history, read the bisect as "29d13606 is the first commit after which the output differs from the reference, and the only change that is still in current main's output", not as a proof that no other commit ever changed it.

## 3. `experiments/cc_loop_tests.py` `headless()` and `data/cc_baseline/manual_headless_cams.csv`

- What the function does (`experiments/cc_loop_tests.py`, lines 71 to 86): it runs the same scripted manual keys through the keyboard source with the cameras on, with `bench_log=out_csv`, and prints the tick rate. **It writes only. It never reads the file and never compares anything.** Its exit code is 0 whenever the run completes. The docstring says "the CSV is compared with the pre-refactor baseline by experiments/cc_bench_compare.py", but nothing in the test does that.
- Where it writes (line 141): `data/cc_baseline/manual_headless_<cams|nocams>.csv`, directly, in place (no temporary file and rename; CLAUDE.md rule 4 asks for rename). Nothing else in `src`, `experiments` or `tools` reads the file (`docs/progress.md` of Dec 8: "read only by cc_loop_tests").
- The file is untracked. Its last write was 2026-12-22 02:53 (the full suite run); the earlier version of 2026-12-08 02:51 is **not recoverable**: it was overwritten in place and I found no copy (`find /` for the name gives only this one file).
- Its SHA-256 today is `3801b219...`, **the same as current main's bench output** from section 1. So the headless test and the bench scenario produce the same bytes, and the Dec 22 write is what current code produces.
- What changed between Dec 8 and now: only a decided change, 29d13606 (Dec 18, M865), as far as the bisect shows. Inference, not verified: the Dec 8 file probably equalled the reference value, because the reference commits cc26e17 (Dec 9) and 88c1281 (Dec 10) have the same SHA (f901347f) and the headless and bench paths agree today.
- The clock fix cannot explain it (section 2).

## Needs a decision (David)

1. Regenerate the manual reference (`cc_bench_regen.sh manual`) for the M865 change, or keep the Dec 10 reference and accept that the bench compare shows a difference? Not done here. Until then `cc_bench_compare.py manual` cannot report "identical" on main.
2. `headless()` compares nothing, so a changed manual output cannot fail the suite. Add a compare, or leave as is? Not changed.
3. The unexplained third value at 82842554: investigate, or ignore?

## Noticed, not changed

- `experiments/cc_loop_tests.py` line 141 overwrites `data/cc_baseline/manual_headless_cams.csv` in place (rule 4).
- The environment record of the CURRENT baseline (`manual_reference_20261210_88c1281.environment.txt`) is now stale: 53 pip packages were added on Dec 21. This does not change the bytes (section 2) but it makes the compare tool report exit 4 for every run until a new reference or record exists.

## Technical block

- Logs: `data/logs/dec24/d1_manual_20261224_042436.{log,csv,environment.txt}`, `d1_compare_20261224.out`, `d1_ref88c1281.{log,csv}`, `d1_eef78c2f_pre.{log,csv}`, `d1_eef78c2f.{log,csv}`, `d1_bisect_run.log`, `d1_bisect_steps.txt`, `d1_bis_<hash>.{log,csv}`.
- Scratch tooling (not in the repo): `mkwt.sh` (worktree with symlinks), `bisect_step.sh`.
- Nothing regenerated, no file in `experiments/baselines/` or `data/cc_baseline/` touched.
