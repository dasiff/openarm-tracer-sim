# Test runner: automatic usual time (item 1b, Dec 14)

Branch p1b-runner-medians (worktree ot-p1b, from main 9bdec34). Decision: David, Dec 14: a test's usual time is the median of its last few successful runs, updated automatically. Rows M650 to M653 (docs/mpvi_decisions.md). No MuJoCo run; pure runner tests only.

## What changed

| File | Change |
|---|---|
| experiments/run_timed.py | Every exit-0 run appends its counted guest seconds to data/runner_history.csv (git-ignored). Usual time = median of the last HISTORY_N = 5 recorded runs. Limit = max(3 x usual time, 600 s). No history: the M630 seed median (experiments/test_medians.csv), then the floor. Writes: exclusive lock, temp file, fsync, rename. Failed and timed-out runs are not recorded. Each pass logs a HISTORY line with the new usual time. |
| experiments/runner_stubborn_fixture.py | New. A process that traps SIGTERM and never exits. In no suite list. Used only by the self-test. |
| experiments/runner_limits_selftest.py | 48 checks (was 29). New: H1 to H15 (auto-median rules, seed fallback, pass/fail/timeout recording, six concurrent writers, failed rename keeps the old file). C now uses the fixture (real KILL path). D uses the fixture (HUNG path, liveness mocked) and checks the fixture is dead. Clears its own old captures at the start. |
| README.md | Time-limit paragraph rewritten for the automatic median and the self-test. |
| docs/design_plan.md | Section 20: status and the automatic-median bullet. |
| docs/mpvi_decisions.md | M630 note; rows M650 to M653. |
| docs/progress.md | Task log. |

N chosen: 5 (PROVISIONAL, David said "last few"). Floor 600 s and the 3 x factor are unchanged (PROVISIONAL, M630).

## Self-test

`python experiments/runner_limits_selftest.py`: **48 of 48 checks pass** on the final code (about 1 minute). Earlier runs of the same file failed only on the two issues fixed in the next commit (stale captures from the previous run; a name clash with a local variable in the self-test).

## KILL and HUNG paths

- **KILL (check C, real process):** the fixture ignores TERM. The runner waits 10 s, sends KILL, the process dies. Result: TIMEOUT, exit 124, log line "stopped by KILL", capture directory written, process gone.
- **HUNG (check D):** the liveness check is mocked to always report "alive", because a process that survives KILL cannot be produced safely. The fixture does receive TERM (trapped) and KILL (real). Result: exit 125, HUNG.txt in the capture, log line "REBOOT NEEDED", the run carries on. The fixture is dead afterwards. Note: the real HUNG case (a process that cannot be killed) is not tested; only the code path.

Found while writing D: Python's Popen reaps a dead child when the Popen object is garbage-collected, so a waitpid in the self-test fails with ChildProcessError. The check now looks at /proc instead. The runner itself is not affected.

## Checks of the history (H1 to H15)

- Timed-out sleeper, stubborn fixture, HUNG test: not recorded.
- Passing quick run and the flaky test's passing rerun: recorded once each. The flaky first run (timeout): not recorded.
- Median of the last 5, not of all runs: rows 300 x5 then 1000 x3 give 1000 (all eight rows would give 300); limit 3000 s.
- Two runs (300, 600): median 450, limit 1350 s. A third run (3000) moves the median to 600.
- No history, M630 seed: 3 x 777.2 s. No history, no seed: floor.
- Six processes x five rows at the same time: 30 rows, none lost.
- Rename fails: the history file stays byte-identical.
- Exit-1 run: not recorded; exit-0 run: recorded.

## Choices made (marked PROVISIONAL)

- **Recorded value = counted guest seconds, not wall clock.** The limit is applied to guest seconds, so the history uses the same measure. A VM stop (the Dec 11 73-minute one) would otherwise inflate the median.
- **History file: data/runner_history.csv** (git-ignored, machine-local). Not committed, so the suite does not dirty the repo on each run. The main repo will start its own history after the merge.
- **N = 5** (M650).

## Needs a decision

1. **Seed for a test with no history (M653).** Until a test's first pass is recorded, its usual time comes from experiments/test_medians.csv (the M630 table). Options: (a) keep the table as the seed (the worker's choice, in place); (b) no seed: the 600 s floor until the first pass. With (a), the first limit can be 3 x a measured time, which is tighter than the floor for the long tests (for example landing_cue_test seed 1245.6 s gives 3737 s).
2. **N** (5 now). Alternatives: 3 (faster to follow change, noisier) or 7 (steadier).
3. **HUNG path does not stop the run** (open from the M630 report; unchanged). The run carries on after a HUNG test; the next tests may be slowed by a stuck process.

## Not done

- The full suite was not run (not asked; no MuJoCo here).
- No real timed-out MuJoCo test; the HUNG case is mocked (see above).
- Nothing pushed. No merge. Branch p1b-runner-medians, three commits.

## Commits

- 6f37249 runner: automatic usual time (M650, history, self-test H1 to H15)
- 4eca01b fixture and self-test KILL and HUNG checks. Its commit message says "(M651)"; the decision row for the fixture is **M652** (M651 is the history file). The message is wrong; the code and docs are right.
- Docs and report commit: the last commit on p1b-runner-medians (see git log).
