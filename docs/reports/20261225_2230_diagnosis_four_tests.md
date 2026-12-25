# Read-only diagnosis of four tests (Dec 25, Shabbat brief, Part 1 item 7)

Written for: David. Nothing was changed for this report. Evidence: the full-suite logs of Dec 25 (`data/logs/suite_dec25_full_<test>.log`), earlier suite logs, and re-runs of single commits in clean copies (`data/logs/dec25/p1/`).

## 1. gripper_force_test (fails 33 of 34 on today's code)

**What fails.** One check: with the free beaker closed on at a 2 N limit, "each finger's contact force is the limit within the beaker's weight along the closing axis (plus or minus 0.10 N)". The two fingers measured 1.884 N and 2.154 N. The average (2.019 N) is fine, the 1 N closing on the welded beaker is fine, the ceiling closing is fine; only the split between the two fingers in the free 2 N closing is 0.05 N more uneven than the test allows. On Dec 22 the same closing gave 1.938 and 2.100 N and passed.

**When it began.** I ran the test in clean copies: at commit 297754d4 (the parent of the hotplate free-joint work) it passes 34 of 34; at c21b2c4a (Dec 24, "Step 2: apply_task_poses and place_hotplate write the hotplate's place as qpos (free joint)") it fails with exactly today's numbers (1.884 and 2.154 N). The commit in between (0ff70690, which only made the hotplate free-jointed) cannot be used: with no start pose written the hotplate sits at the world origin and the run did not finish in 40 minutes (stopped by me).

**Plain-language cause.** The hotplate became a free-jointed object on Dec 24. That adds one more free body to the physics problem the solver works on every step, and the split of a squeeze between the two fingers of a free, slipping beaker depends on how the solver orders and solves its constraints. The gripper's force control itself is unchanged (the force at the actuators is 2.00 N on both fingers, and the welded-beaker 1 N closing, which measures the force control without slipping, passes). The check's band (the beaker's weight along the closing axis plus 0.02 N, 0.10 N here) was set from measurements before the hotplate was free-jointed. I cannot prove from this evidence that nothing else changed in that commit pair; the numbers moved by 0.05 N and nothing else in the test moved.

**Options (David's choice, a number):** widen the band for the free 2 N closing, or re-measure the split on today's scene and set the band from that, or accept the red check as a known solver effect.

## 2. mpvi_monitor_test (fails 14 of 15)

**What fails.** The check "a drop during the pick fails the step with the drop's reason ... and the plan advances to the place, which finishes the plan". It expects the place step to run after the failed pick and to be marked done.

**Cause.** The rule of row M944 (Dec 20): after a failed pick, every later step that names the picked object is skipped. The log of the run says exactly this: "segment 2/2 (Place the beaker on the hotplate) skipped: pick of beaker failed after 1 tries". The test was written before M944 and still expects the old behaviour (place runs). Every other check of the test, including the drop-during-navigation cases, passes. This is the same cause as forced_failed_pick_test (which I updated, see row M1061); it is a test expectation that is out of date, not a bug in the monitor.

## 3. search_display_isolation_test (crashes)

**What fails.** `TypeError: state size should equal mj_stateSize(m, sig)` at `mujoco.mj_setState(model, data, rec["initial_state"], STATE_SPEC)`.

**Cause.** The test replays a recorded run from Dec 11 (`data/demo_record/rerun_staging_20261211_0250`). That recording stores the physics state of the old scene, which had 105 position values. On Dec 24 the hotplate became free-jointed (commit 0ff70690: "nq 105 -> 112"), so the scene the test rebuilds now has 112, and the stored state no longer fits. It passed on Dec 22 (before the change) and crashes now. Nothing in the display code is wrong. The fix is to re-record that run on the current scene, or to list the recording as stale (`docs/STALE_RESULTS.md` does not mention it).

## 4. nav_pipeline_follow_localizer_test (unstable results)

**What the record shows.** It is not one test giving different answers for the same code. The results so far:

| When | Code | Result |
|---|---|---|
| Dec 22 04:14 | main bfbeb68b | 13 of 14 (a verdict-list check) |
| Dec 25 17:33 | main 84dc3e01, suite, 4 GB cap | killed at 31 s (exit 143): the suite gave it too little memory |
| Dec 25, alone, 6 GB | main with today's changes | 14 of 14 |
| Dec 25, alone, 6 GB | 02a65ddc (before today) | 5 of 14: the first step failed with "DRIVE: no route from (0.70, 3.40): can't line up" |

**What I found.** Every random number in this test is seeded (the localizer's default seed 0, the stance sampler's seed 20261204, the full-check seed 11), so a repeat on identical code should repeat. The stance sampler reports a different count of attempts in the two Dec 25 runs (30143 against 30178 attempts for the same 10000 kept stances): the code differed between them (today's task B changed the hotplate's catalogue height from 0.06 to 0.068 m, which the stance search sees), so the chosen stance, and with it the route the follower must find, can differ. So the 5 of 14 and the 14 of 14 are most likely two different stances, not run-to-run noise. This is a hypothesis: I did not run the same commit twice. The Shabbat full-suite runs (main, then hotplate-camera) give two more data points, now at the 6 GB cap (row M1060): if main's result equals the Dec 25 6 GB run, the test is stable on identical code.

**The 4 GB kill is a separate, real problem and is fixed in the runner:** the test needs about 6 GB, so it is on the suite's 6 GB list now.
