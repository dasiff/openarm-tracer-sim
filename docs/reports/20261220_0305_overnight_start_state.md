# Overnight run: start state and cleanup (2026-12-20 03:04:05 UTC)

## Memory and swap before cleanup
```
               total        used        free      shared  buff/cache   available
Mem:            9426        1873        4602         190        3445        7552
Swap:           4095         966        3129
NAME      TYPE SIZE   USED PRIO
/swapfile file   4G 966.1M   -1
```

## Processes and tmux sessions at start
```
 772003       1  392764  3856 tmux new-session -d -s dec14_A bash /home/vboxuser/runs/dec14_queue/daemon_A.sh
 772004  772003  392764  3156 bash /home/vboxuser/runs/dec14_queue/daemon_A.sh
 772006  772003  392764  3524 bash /home/vboxuser/runs/dec14_queue/daemon_B.sh
 805829  772003  390364  3492 bash /home/vboxuser/runs/dec14_queue/tools/prio_workers.sh
1002857 1002627  353882  3616 bash experiments/run_capped.sh /home/vboxuser/runs/dec14_queue/tests/p0_cmdbridge_8gb/command_bridge_test.runlog bash -c .venv/bin/python experiments/command_bridge_test.
dec14_A: 1 windows (created Mon Dec 14 15:03:59 2026)
dec14_B: 1 windows (created Mon Dec 14 15:03:59 2026)
dec14_prio: 1 windows (created Mon Dec 14 15:43:58 2026)
```

## Live runs left alone
- safety_filter_shapes_test.py, safety_filter_sequential_push_test.py, safety_filter_touch_test.py (pids 1581299, 1581088, 1581439): started under 2 minutes before, logs in the main folder data/logs written at 03:01. They belong to another live session; not touched.

## Stopped (stale leftovers of the Dec 14 queue; no output since Dec 15)
- run_capped.sh waiting job pid 1002857 (and wrappers 1002627, 1002626): command_bridge_test with an 8 GB cap, polling for admission since Dec 15, never started. Last log lines:
```
=== waiting (02:49:20): budget 8.000 GB, committed 0 GB by 0 other job(s), need 8 GB, MemAvailable 7.472 GB
=== waiting (02:54:22): budget 8.000 GB, committed 0 GB by 0 other job(s), need 8 GB, MemAvailable 7.470 GB
=== waiting (02:59:38): budget 8.000 GB, committed 0 GB by 0 other job(s), need 8 GB, MemAvailable 7.473 GB
```
- daemon_A.sh 772004, daemon_B.sh 772006, prio_workers.sh 805829 in tmux dec14_A / dec14_B / dec14_prio (last daemon.log line: 2026-12-15 08:39:50 B END 112_bc_1c2_fec69b91 exit 0).

Outcome: all six processes exited on SIGTERM within 60 s; no SIGKILL needed; the tmux server ended with them (no tmux sessions remain).

## Memory after cleanup
```
               total        used        free      shared  buff/cache   available
Mem:            9426        1816        4648         190        3456        7610
Swap:           4095         963        3132
```

## Memory condition
Brief asks for at least 9 GB free. The VM has 9.4 GB in total, so this can never hold; MemAvailable is the usable number. Jobs run one at a time within the run_capped caps.

## Short documents-only task (start of run, item 4)
Already done before this run: branch design-stance-area-survey, commit 0ba03ef3 (section 22 and rows M866 to M893). The brief's list of answers was checked against it; no further change made.
