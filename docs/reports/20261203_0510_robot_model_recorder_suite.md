# Robot model shared per process, recorder flushed to disk, overnight suite, mpvi replay (task 4d5f, round 4)

Date 2026-12-03 (runs 02:00 to 05:02). Previous report: docs/reports/20261203_0130_direct_memory_ik.md.
Result: full suite 74 of 75 exit 0; the one failure is mpvi_text_test (GEMINI UNAVAILABLE in the live run). The cache-only replay of mpvi_text_test failed with LLMCacheMiss. main was NOT pushed (the push rule's condition is not met); backup-dec2 was pushed.

## 1. One robot model per filter build (M393)

Change: src/safety_filter/robot_model.py shared_robot_only_model() compiles the robot-only model once per process; src/safety_filter_plugin.make_sim_plugin uses it for the resolver's shapes and for the braking feed's shapes (each RobotShapes keeps its own MjData). Read-only use: a search of src/safety_filter found no writes to the model after compile.

Behaviour comparison (same code path, same seeds; captures written by scratch/4d5f/fidelity/capture.py):

| Run | Calls | Compared fields | Result |
|---|---|---|---|
| command_bridge_test (filter on) | 2114 | t, sent (2x7), status, methods, worst_gap, fraction, plugin | identical (worst_gap is NaN in every call, equal in both) |
| forced stance, drop_trace (filter on) | 6150 | same | identical |

Peak memory (process RSS, /usr/bin/time):

| Run | Before (HEAD 8027ff8) | After item 1 | Cap |
|---|---|---|---|
| command_bridge_test, filter on | 6,355,064 kB (6.36 GB; exit 0 although above the cap) | 6,049,116 kB (6.05 GB) | 6 GB (6,291,456 kB) |
| forced stance, filter on | 4,104,452 kB | 3,740,868 kB | - |

## 2. Recorder flush-and-clear (M394)

Change: src/safety_filter_plugin.py. flush() (called from process at flush_every = 3000 calls) appends the rows recorded since the last flush to <run>.parts (per key: a JSON header with key, dtype and shape, then the raw bytes) and clears them from memory. save() (called from close) flushes the rest and writes <run>.npz with the same keys, dtypes and shapes as before, streamed one key and one chunk at a time, then removes the parts file. arrays() returns the whole record (for the tests). A parts file left by an earlier run with the same name is removed when a plug-in is built. A second close() returns the finished file (found by safety_filter_plugin_test: the second save had rewritten an empty file; fixed in 7b2f7a1).

Checks:
- Synthetic calls (7000, two flushes): all 35 keys equal in value, dtype and shape to the old recorder, except filter_time (a wall-clock measurement) and meta (the save time).
- Real forced stance run (6150 calls): run_20261203_021457.npz equals the old run_20261203_020257.npz on every key except filter_time, braking_time and meta (6150 rows each).
- Long synthetic run (150,000 calls, scratch/4d5f/fidelity/recorder_long.py): old recorder RSS 146 MB to 316 MB (about 1.1 KB per call, still growing); new recorder 146 to 150 MB, flat at every checkpoint; the final file is 80.1 MB in both.
- The forced run's per-call captures: identical on every call the wrapper could see. The wrapper reads the recorder's last row after each call, and at the two flush boundaries (calls 3000 and 6000) the rows have just been cleared; those two calls were skipped by the wrapper, not by the filter (the recording itself has all 6150 rows).

## 3. Tests before the suite

| Test | Result | Exit | Peak (kB) |
|---|---|---|---|
| command_bridge_test (filter on, under the 6 GB cap) | 21 of 21 | 0 | 6,058,408 |
| safety_filter_plugin_test | 19 of 19 (the recording-flush check now asserts the parts file during the run and the npz at close) | 0 | - |
| safety_filter_plugin_smoke | exit 0 | 0 | - |
| safety_filter_braking_test | exit 0 | 0 | - |
| safety_filter_braking_b_test | exit 0 | 0 | - |
| safety_filter_braking_j_test, _k_, _l_, _m_ | exit 1 (FileNotFoundError: data/safety_filter/plugin_runs/brkZ8_phaseI_20261117_193334.npz) | 1 | not in run_tests.sh; the file exists only in the other worktree (openarm-tracer-sim-sf-d); pre-existing, unrelated to this round |

## 4. Overnight full suite (filter on by default)

Tag 20261203_0222; log data/logs/suite_20261203_0222_summary.txt; start 02:22:45, end 04:57:35 (about 2 h 35 min, including mpvi's live retries).

| Count | Value |
|---|---|
| Entries | 75 |
| Exit 0 | 74 |
| Exit non-zero | 1 |
| Skipped | 0 |

Failures (all of them):

| Test | Result | Cause |
|---|---|---|
| mpvi_text_test (live run, default mode cache_or_live) | 7 of 13 checks; exit 1 | GEMINI UNAVAILABLE: the vision check of segment 2 (gripper_closed, 63.75 s) was a cache miss; three refresh retries (60 s each, rate or quota) then 504 DEADLINE_EXCEEDED; the plan failed at segment 2. The other six FAIL lines follow from the same missing vision reply (the grounded-objects line, the log-shape line, the verdict line, the return-home line). |

No new failures and no known failures besides mpvi.

## 5. mpvi_text_test: live and replay

- Live run (suite, 04:45 to 04:53): the planner reply came from the cache (key d4d9caeda5a5); the stored vision reply for this scene was not present, so one live vision call was made; it failed with 504 after the refresh retries. Live calls attempted: 1, failed: 1.
- Cache-only replay (--mode cache_only, run_capped, 05:00 to 05:02, log data/logs/t4d5f6_mpvi_replay_20261203_0458.log, exit 1): 0 live calls (no refresh line; the mode is cache_only). The planner reply is found, but the vision reply for this image (key 0df65eeeec51, image 8e9a2df787cf) is not stored, so the replay stops with LLMCacheMiss at segment 2.
- The replay does not confirm the run. It needs the vision reply stored, which needs a live call that succeeds. The test's line "the stored replies match the current scene (no cache miss)" passes because it checks only the planner reply.

## 6. Push decision

Rule (David, authorised): push local main to origin main if every test passes, or if the only failure is mpvi_text_test failing with GEMINI UNAVAILABLE. Otherwise push the current state to backup-dec2.

- The suite: the only failure is mpvi with the GEMINI UNAVAILABLE label: met.
- The cache-only replay (instruction 5): exit 1 with LLMCacheMiss, not GEMINI UNAVAILABLE: not met.
- Decision: main NOT pushed; the current state pushed to backup-dec2. If you read the replay as a consequence of the same Gemini outage, main can be pushed once the vision reply is stored (a later live run) or once you say so.

## 7. Decision notes (no code)

- M392: the trial run rejecting draw 7 (OVER stall 34.4 mm after the pick-path IK change) is correct: the full check is a cheap screen, and the trial run catches what it lets through.
- M384: no exemption of the hand from the hotplate while placing (the hotplate may be hot; the small allowed-contact margin is intended). Link 7 (wrist) stays out of the hand exemption.

## 8. Commits (this round)

cb1463d (item 1, M393); 94a7d86 (item 2, M394); 7b2f7a1 (item 2 follow-up: second close, plug-in test); 6785489 (progress before the suite); this report's commit (progress DONE, decision notes M384 and M392).

Files: src/safety_filter/robot_model.py, src/safety_filter_plugin.py, experiments/safety_filter_plugin_test.py, docs/mpvi_decisions.md (M393, M394; decision notes on M384 and M392), docs/progress.md, this report. Scratch (outside the repo): /home/vboxuser/scratch/4d5f/fidelity/ (capture.py, recorder_equiv.py, recorder_long.py, mem_profile.py, chain scripts).

## 9. Not done

- Full suite not re-run after the mpvi decision; mpvi's replay not confirmed.
- Pre-existing: braking_j, _k, _l, _m tests need a recording from another worktree (not in the suite).
- Recorder: an interrupted run leaves the parts file and no npz (the old periodic rewrite left the last saved npz); a recovery tool is not built.
- Per-plug-in robot model compile is shared per process; the first build still compiles it once.

## 10. Remote

main: local 20261203_0222 head (see push output); remote main unchanged at 6a489d3928593701e5e1f1401f812e19f5564214 (not pushed).
