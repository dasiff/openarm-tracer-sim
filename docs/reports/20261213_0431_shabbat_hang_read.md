# Shabbat test hang: what the recorded data shows

Written 2026-12-13 04:31 UTC. Worktree `/home/vboxuser/projects/ot-runner`, branch `runner-time-limits` (from suite-speedup, HEAD c39b0d1). Read-only: no change in src/ or config, no simulations.

Sources: runner logs in `/home/vboxuser/projects/openarm-tracer-sim-speedup/data/logs` (`suite_shabbat_lanes_*`, `shabbat_lanes_driver.out`, `shabbat_stance_select_pipeline_rerun.log`, `suite_ovn_main3b3bf20_*`); the run manager's Incidents in `docs/reports/20261211_shabbat_run.md` (main); report `20261212_0815_suite_lanes_job1.md`; the kernel and user journal (boot 0 starts Dec 8 16:07 UTC, persistent, nothing lost); sysstat files `/var/log/sysstat/sa06`–`sa13` (10-minute samples, per-CPU data included).

## Answer

**Most likely cause: the whole VM stopped running for about 73 minutes, from about 16:26 to 17:39 UTC on Dec 11.** The stance test was frozen inside that stop. It was not deadlocked and it was not stopped by memory pressure. The stop looks like it came from outside the guest (VirtualBox pause, or a host stall or suspend): the host clock moved 4,395 s while the guest did not run.

Confidence:

| Claim | Confidence |
|---|---|
| The VM stop explains the silence from 16:26 to 17:39 | high (about 90 %); four independent sources agree (section 2) |
| The stop started outside the guest kernel (host side) | high (about 85 %); which host component (VirtualBox pause, host suspend, host overload) cannot be told from these logs |
| The test deadlocked | low (under 5 %) |
| Memory pressure caused the stall | low (under 10 %) |
| A guest kernel or GPU-driver stall caused it | low (under 5 %) |
| Why SIGKILL had no effect from 17:45 to 17:48 | not explained (section 5) |

## 1. Timeline (UTC, Dec 11)

| Time | Event | Source |
|---|---|---|
| 15:41:29 | Run 1 starts in the alone phase (one sim at a time; the lanes had not started). | runner summary |
| 15:50 to 16:10 | Memory pressure. The sample at 16:00:15 (covers 15:50 to 16:00) shows direct-plus-kswapd scanning at about 3,100 pages/s. The sample at 16:10:06 (covers 16:00 to 16:10) shows swap-out 430 pages/s, direct scan 423 pages/s, swap used 0.33 to 1.31 GB, commit 123 %. | sysstat `sa11` |
| 16:02 to 16:13 | command_bridge, cc_loop, full_check, nav_pipeline_follow run in turn, each in sim.slice. | journal scopes |
| 16:10 to 16:20 | Calm. The sample at 16:20:26 (covers 16:10 to 16:20) shows swap-out 0, no direct scan, MemAvailable 4.47 GB, about one busy core. | sysstat |
| 16:13:17 | `stance_select_pipeline_test` starts in scope `run-p275300` (6 GB cap, MemorySwapMax=0). | journal |
| 16:13:35 | Last vmwgfx "Failed to open channel" line before the gap (section 4, candidate B). | kernel log |
| 16:20:26 | Last sysstat sample before the gap. | sysstat |
| 16:24:27 | Last system journal line before the gap (apt-daily). | journal |
| 16:25:47 | Last write to the stance log (header `3. the replay`). The replay loop prints nothing until it ends (the normal rerun is the same), so this silence is normal in itself. | log mtime |
| 16:25:52 and 16:26:11 | Last host-side and guest-side time-sync samples (Guest Additions `vgsvcTimeSyncWorker`). The stop begins after 16:26:11. | kernel log |
| 16:30 to 17:30 | Five 10-minute sysstat timers do not run. The journal is empty. | sysstat, journal |
| 17:39:06 | rtkit: "canary thread is apparently starving". chronyd: "Forward time jump detected". | journal |
| 17:39:07 | Guest Additions: host time changed by +4,395.2 s; guest clock stepped by +4,374.7 s. Kernel: clocksource "Long readout interval" (4,366 s), blk_mq_requeue_work hogged CPU. | kernel log |
| 17:40:15 | sysstat resumes. All 8 CPUs 98 % idle; swap-in 31 pages/s; no direct scan. | sysstat |
| 17:41:28 | Two gdb attach attempts on PID 275301 are denied (the kernel logs them, so the process was alive). | kernel log |
| about 17:45 | Run manager sends SIGKILL to PID 275301. No effect. | Incidents |
| 17:47:53 | Wrapper killed; run 1 stopped. | runner summary |
| 17:48:17 | Scope `run-p275300` ends: CPU 1 h 26 min 59 s over 1 h 35 min wall, peak 3.6 GB. | journal |

No other scope ran in sim.slice between 16:13:17 and 17:48:07, so the test had no sim running alongside it. Unscoped processes cannot be ruled out from the journal, but the per-CPU samples up to 16:20 show about one busy core.

Note on the end time: the Dec 12 report and the Incidents section say the process exited "about 17:55". The journal puts the end of the scope at 17:48:17, so 17:55 is wrong or refers to something else.

## 2. Why the stop is a VM stop, not a test hang

1. **Two clocks disagree.** The Guest Additions time sync found the host clock 4,395 s ahead at 17:39:07 and set the guest clock forward by 4,375 s. The guest did not run for that time. The kernel's clocksource check also logged a 4,366 s "Long readout interval", meaning the guest was not running between two clock reads.
2. **Timers did not fire.** No sysstat timer ran from 16:30 to 17:30. The gap from 16:20:26 to 17:39:07 (78 min) is the only gap over 20 minutes on Dec 11. Systemd caught up with one run at 17:39:07.
3. **Process accounting.** The stance scope shows 87 min CPU over 95 min wall. Real compute before the stop (16:13:17 to 16:26:11) was about 13 min. 87 minus 73 is about 14 min. The scheduler most likely charged the stop to the running test as CPU time. This is an inference that fits the numbers, not a direct measurement.
4. **The stop started right after the step began.** The log's last write (16:25:47) came just before the stop (about 16:26). Step 3 is silent until its loop ends, so the silence on its own proves nothing. The stop is what explains the next 73 minutes.
5. **Same signature as earlier stops** (section 3).

## 3. The same signature on other days

Each row has a clock step, a soft-lockup line, or a sysstat gap. Each was logged in the journal or the sysstat record.

| Date (UTC) | Evidence | Length (approx.) |
|---|---|---|
| Dec 4 23:55 | Guest clock step 5,427 s (host step 5,421 s) | 90 min |
| Dec 5 07:02 | Guest clock step 25,592 s | 7 h (not checked further) |
| Dec 6 12:26 | Guest clock step 105,875 s | 29 h (not checked further) |
| Dec 6 13:40 to 14:11 | sysstat gap 31 min; soft lockup on a python process of 1,367 s at 14:11:23 | 31 min |
| Dec 6 14:11 to 15:45 | sysstat gap 93 min; "rcu_preempt kthread starved"; guest clock step 5,578 s at 15:45:01 | 93 min |
| Dec 6 19:55 to 20:13 | Soft lockups of 354 to 534 s on three CPUs (python); reboot at 20:27 | about 20 min |
| Dec 6 21:20 to 21:42 | sysstat gap 22 min; soft lockup 798 s (python); "Long readout interval" 856 s at 21:42:21 | 22 min |
| Dec 10 02:00 | "Long readout interval" 274 s; soft lockups of 256 s on two python CPUs; stack traces in IRQ and IPI return paths | about 4.5 min |
| Dec 10 21:46 | Soft lockup 428 s on one CPU (python); trace in IPI return | about 7 min |
| **Dec 11 16:26 to 17:39** | Long readout 4,366 s; host step 4,395 s; sysstat gap 78 min; rtkit and chronyd events; journal empty | **73 min** |
| Dec 13 03:16 | Soft lockup 319 s on CPU 3 (python); 27 s on CPUs 4 to 7 | about 5 min |

The soft-lockup lines name a python PID, not a script, so they cannot say which test was running. Stack traces that sit in interrupt-return or IPI paths are what a vCPU waiting on the host looks like.

The Dec 11 stop is the longest of these, but it is the same kind of event. It is not a new failure type. It also has no soft-lockup line, unlike most of the others; that is not explained.

## 4. Candidates

| Candidate | Evidence for | Evidence against | Verdict |
|---|---|---|---|
| **A. Memory pressure or swap thrash inside sim.slice** | Real pressure 15:50 to 16:10 (direct scan, swap-out 430 pages/s). Swap is 4 GB and was 1.26 GB used at 16:20. | The job could not swap: `run_capped.sh` sets MemorySwapMax=0 on each job scope, and sim.slice itself is MemorySwapMax=0. The Dec 11 18:15 memcg dump shows "swap limit 0 kB" for a job scope. The stance job peaked at 3.6 GB under a 6 GB cap, with no OOM for its scope. Pressure ended by 16:10 to 16:20 (calm sample), before the 16:26 stop. No samples exist from 16:20 to 17:39. After resume, swap-in was at most 31 pages/s with no direct scan. | Unlikely as the cause (under 10 %). Memory pressure existed earlier, but not at the stop. |
| **B. Guest kernel or GPU-driver stall** | vmwgfx "Failed to open channel" lines at 15:41 to 16:13 and 18:14 (kernel). blk_mq "hogged CPU" lines after resume. | `hung_task_timeout_secs` is 120 and the detector is on, but no "blocked for more than 120 seconds" line exists in boot 0 (Dec 8 to 13). No soft lockup in the window. The vmwgfx lines also appear in periods with no stop, and they stop at 16:13:35, which is not the stop's start. The blk_mq lines appear on many days without a stop. The host clock moved while the guest did not, which points outside the guest. | Unlikely as the initiator (under 5 %). |
| **C. Deadlock in the test** | The log stopped at step 3. The process ignored SIGKILL and stayed in state R. | The stop covers 73 of the 87 min of CPU. The test passed alone in the Dec 11 baseline (777 s, 7/7 checks, 06:38 to 06:51), in the Dec 12 speedup rerun (07:45 to 07:56, 7/7, replay bit-identical) and on main (07:56 to 08:07, 7/7). A deadlock inside the test would not make a process ignore SIGKILL. | Unlikely (under 5 %). |
| **D. VirtualBox host stall or pause** | The host clock moved 73 min while the guest did not. Sysstat gap, timer misses, rtkit and chronyd events, and an RCU kthread starved in the same window. Ten similar events since Dec 4, all with a clock step, a soft lockup or a sysstat gap. Soft-lockup stacks in IRQ and IPI paths. | No host-side log is available here. Pause, host suspend and host overload cannot be told apart. | **Most likely (about 85 %)**, with the host-side origin unconfirmed. |

## 5. Open: why SIGKILL had no effect

- After resume the guest was idle. The 17:40:15 per-CPU sample shows all 8 CPUs at 98 % idle, so the process was not waiting behind other load.
- The run manager recorded state R, signal pending, and schedstat unchanged at about 17:45 to 17:47. Nothing recorded its wchan, kernel stack or per-thread state at that point.
- The scope ended at 17:48:17, about 30 s after the wrapper kill at 17:47:53.
- Possible explanations, none testable from these logs: a vCPU still stalled after resume (per-CPU sysstat cannot show a vCPU that the host was not running); the process stuck in a kernel path that returns only on some later event; or an error in the manager's observation.

## 6. Corrections to the Dec 12 report (c39b0d1)

- **Exit time.** The journal puts the scope end at 17:48:17, not "about 17:55".
- **Timeout claim.** The report says a per-test limit of 3 times the reference "would have ended the stall at about 16:52". That is wrong for a VM stop. Timers do not fire while the guest is stopped. The scope's 95-min wall time suggests the guest's monotonic clock also jumped at resume, so a timeout would have expired at about 17:39, not 16:52, and about 6 min before the manual kill rather than 55.
- **Cause.** "Cause: not found" can now be narrowed to a VM stop with a host-side origin (sections 1 to 4). The rerun evidence still holds: the test passes.

## 7. What the recorded data cannot decide (for item 15)

1. **Which host component stopped the VM.** Needs host-side records: the VirtualBox VM log and the host's power, suspend and load records for Dec 11 16:00 to 18:00 UTC. None are on this guest.
2. **Why SIGKILL had no effect from 17:45 to 17:48.** No wchan, kernel stack or per-thread state was recorded.
3. **Memory from 16:20 to 17:39.** No sysstat samples exist for that window, so a brief memory event cannot be excluded. The job could not swap, which limits how much it matters.
4. **Whether earlier stops hit this test.** The soft-lockup lines name only PIDs.
5. **Six baseline exit-143 kills (Dec 11 05:46 to 07:09).** Sysstat shows no VM stop in that window and the summary does not say why the tests were killed. Also in that window: canary-starving lines at 05:54, 06:00 and 06:08 to 06:15, and an OOM-killer event in user.slice at 06:05:48 with no kernel dump. The cause is not in the logs.

## 8. What item 15 should capture (PROVISIONAL)

- **Heartbeat.** A process that writes a timestamp to a file every 5 to 10 s (PROVISIONAL), flushed to disk. A gap in the file marks a stop, from outside the test, with no cooperation from the test.
- **Sampling rate.** Memory, swap and CPU every 10 s, not 10 min. The 10-minute sysstat cadence gave no sample inside the 73-min stop.
- **Stop record.** On a runner timeout or kill, write `/proc/<pid>/status`, `wchan`, the kernel stack and the schedstat for each thread, and the scope's properties.
- **Kernel log.** Keep the Guest Additions time-sync lines and the clocksource lines; they already show stops.
- **Host side.** The VirtualBox VM log and host power events for the same window.
- **Timeouts.** Guest-timer timeouts will not fire during a stop. A timeout alone cannot separate a stop from a hang; the heartbeat can.

## Needs a decision

1. **Host logs.** Get the VirtualBox VM log and the host's power and load records for Dec 11 16:00 to 18:00 UTC. Only the host owner can. Options: (a) request them now; (b) decide the guest-side capture is enough for item 15. Not chosen.
2. **Heartbeat scope.** Should the item-15 heartbeat be written by the test runner (every job) or only by the lanes runner (a single process)? Options: (a) the runner, for every job; (b) a separate watcher process. Not chosen.
3. **Hang guard.** Should the hang guard in the Dec 12 report be built on a heartbeat rather than a timeout, given that timeouts do not fire during a stop? Options: (a) heartbeat-based guard; (b) timeout plus heartbeat check; (c) keep the Dec 12 proposal as written. Not chosen.
