# Test runner time limits (M630)

Written 2026-12-13 04:40 UTC. Worktree `/home/vboxuser/projects/ot-runner`, branch `runner-time-limits` (from suite-speedup). Build commit b874081; docs and this report in the next commit. Not pushed. The full suite was not run (not asked).

## Headline

- Built: a per-test limit, VM-stop time not counted, a capture on timeout, TERM then KILL, HUNG for a process that survives KILL, and one rerun alone of each timeout at the end. Both runners use it (`run_tests.sh` serial, `run_tests_lanes.sh` lanes).
- Self-test `experiments/runner_limits_selftest.py`: **29 of 29 checks pass** (about 1 minute, no MuJoCo). Log: `data/logs/selftest_runner_limits_20261213_043823.log`.
- Limit values are PROVISIONAL: 3 x median, floor 600 s, VM-stop gap 30 s. From the data, the worst of 239 normal runs was 1.86 x its median and none was over 3 x, so 3 x is not tight for the long tests; the floor covers the short ones, where 3 x is seconds.
- Under the new rule the Dec 11 stance stall would have been cut at about **18:05 UTC**, not 16:52 as the Dec 12 report said. The 73-min VM stop is not counted, so the limit (3 x 777 s = 2332 s) runs out about 1558 s of guest time after the resume at 17:39. The run manager had already killed it at 17:45, so this limit would not have been what stopped it.

## What was built

| File | What it does |
|---|---|
| `experiments/run_timed.py` | Runs one test under its limit. Limit = max(3 x median, 600 s); no record = 600 s. Clock check every 1 s; a gap over 30 s is a VM stop, logged and not counted. On timeout: capture, TERM (10 s), KILL (30 s), then TIMEOUT (exit 124) or HUNG (exit 125). |
| `experiments/runner_hook/sitecustomize.py` | Put on PYTHONPATH by run_timed. Registers faulthandler on SIGUSR1 (all threads, to a per-test stack file). Chains to any other sitecustomize on the path (none in this venv). No test file is edited. |
| `experiments/test_medians.py` → `experiments/test_medians.csv` | Medians from the suite summaries and the job's own `/usr/bin/time` elapsed time, from `data/logs` here and in the speedup worktree. Uses exit 0 and 1 runs only (killed, rejected, timed-out runs are left out). 81 tests. |
| `experiments/run_timeout_reruns.sh` | Reruns the queued TIMEOUT jobs once, through run_capped, after all lanes have finished. Both results stay in the summary. |
| `experiments/run_tests.sh`, `experiments/run_tests_lanes.sh` | Each job runs through run_timed; 124 and 125 are marked in the summary; a 124 is queued for the rerun. `runner_limits_selftest` added to the list. |
| `experiments/runner_limits_selftest.py` | The self-test (below). |

Capture on timeout goes to `data/logs/suite_<TAG>/hang_<test>_<HHMMSS>/`: `stack.txt`, `proc.txt` (status, wchan, kernel stack, schedstat for each process and each thread), `free_m.txt`, `swap.txt`, `meminfo.txt`, `cgroup.txt` (memory.events, memory.pressure, memory.current, memory.max, swap, cpu.stat), `ps.txt`, `kernel_tail.txt` (`journalctl -k -n 200`), `capture.txt` (which items worked). A failed item is written as an error file; the capture does not stop the stop. Runner log: `data/logs/suite_<TAG>_runner.log`.

## Self-test results

| Group | Checks | Result |
|---|---|---|
| A sleeper over a 3 s limit | 8 | TIMEOUT (124); 9 capture files; stack names the sleeping line; sleeper gone after the stop |
| B quick pass | 1 | exit 0 |
| C process ignoring TERM | 2 | TIMEOUT after KILL (124), not HUNG |
| D HUNG path (liveness mocked) | 3 | HUNG (125); HUNG.txt written; "REBOOT NEEDED" logged |
| E VM stop, fake clock: none / monotonic jump / realtime jump of 4400 s | 5 | all exit 0 with limit 200 guest s; each jump logged as about 4400 s; control logs none |
| F timeout then queued rerun alone | 3 | first run 124; rerun passes; summary keeps both lines; own log |
| G medians table and limit rule | 6 | 81 rows; 3 x 777.2 s = 2331.6 s; unknown and short tests get 600 s; `bash -n` clean on the three scripts |

Real capture from the sleeper (not mocked): the SIGUSR1 stack dump showed the sleep line. `/proc/<pid>/stack` returned Permission denied (the user is not root), recorded as an error as designed. `journalctl -k` was readable (200 lines). The cgroup path was found from `/proc/<pid>/cgroup`.

## Not tested, and why

- **HUNG is only mocked.** A process that survives KILL cannot be made safely. The liveness check is injected, so the HUNG path runs without a stuck process.
- **VM stops are only simulated.** The clock jumps are injected. No real VM stop was observed, so the 30 s threshold is untested against a real stop.
- **Not run in a suite.** The full suite was not run (not asked). A real timed-out MuJoCo test was not produced.
- **Summary line is emulated in F.** The rerun test writes the TIMEOUT line the way `run_tests.sh` does, because running a real test list is out of scope. The rerun script itself runs for real.
- **Lanes plan:** `runner_limits_selftest` has no reference peak in the lanes plan, so `suite_lanes.py` will run it alone at 6 GB. It is a pure script; a lower cap would be fine (noted, not changed).
- **Medians are from Dec 11-12 runs.** `test_medians.csv` must be rebuilt after new runs (`python experiments/test_medians.py`). The stance test's median is from one run (n=1).

## Needs a decision

1. **Floor and multiplier (600 s, 3 x).** Options: (a) keep 600 s and 3 x (PROVISIONAL now); (b) 900 s floor; (c) 1800 s floor for tests with no record. Not chosen.
2. **VM-stop gap (30 s).** Options: (a) keep 30 s; (b) 60 s, fewer false stops, slower to notice a short real stop. Not chosen.
3. **Guest time or wall time.** The limit counts guest time only, so a VM stop never fires it. A real hang during a stop is then not cut until the guest runs on. Options: (a) keep guest time (as built); (b) count wall time too, so a stop uses up the limit. Not chosen.
4. **A HUNG process keeps its memory.** A process that survives KILL keeps its memory until reboot. run_capped counts only the caps of jobs it started, so the budget will not see it, and the next jobs may overload the VM. Options: (a) stop the whole run at HUNG (the report says reboot needed); (b) carry on with a smaller budget until reboot; (c) carry on as now. Not chosen. The run as built carries on (manager's rule).
5. **Tests with no record** get the floor. A new test with a long run would be cut at 600 s. Options: (a) floor for no record (as built); (b) a larger default for no record. Not chosen.
6. **Medians rebuilt by hand or per run.** Options: (a) by hand (as built); (b) the runner rebuilds the table at the start of each run. Not chosen.

## Commits

- b874081: build (run_timed, test_medians and csv, runner hook, run_timeout_reruns, selftest, runner wiring). Self-test run before the commit: 29 of 29.
- Next commit: docs (`docs/mpvi_decisions.md` M630 row, README "Time limits" paragraph, `docs/design_plan.md` section 20, `docs/progress.md`, this report).
