# Demo attempt 1 (seed 20261216): why the place failed (read-only diagnosis)

Source: data/logs/pdemo_s20261216_rec_20261215_131224.log in the worktree ot-demo (branch p-demo-video, commit 6cb2c87e). The recording and
no-record runs are identical (same stance, same handover at 147.63 s, same outcome). Video: ot-demo/data/demo_videos/demo_seed20261216_TIMEOUT.mp4.
Read only: no code or test changed.

## What happened (sim time, s)

- 147.63  drive done, handover to the pick (segment 2/3).
- 154.89  DOWN; 158.65 IN (pad centre down to the beaker's grasp height).
- 166.20  IN STALL: the hand stopped for 2.0 s, 6.3 mm from its waypoint, outside the 5 mm stop tolerance. The recovery runs (0 re-attempts left).
- 166.55  recovery opens the gripper. CLOSE never ran.
- 167.55  gripper_opened check (logged only): "the beaker is not held: finger travel 44.5 mm, beaker 8 mm from the pad centre".
- 178.35  segment 2/3 "done". No grasp check was ever made for it.
- 178.36  place starts with an empty hand. OVER STALL at ~180 s: 119.5 mm from its waypoint (tolerance 15 mm). Recovery opens.
- 183.52  completion check FAIL: the beaker is not on the hotplate (x offset 0.1976 m, y -0.0064 m; allowed half-extent 0.065 m). Gave up; plan finished (TIMEOUT).

## Root causes

1. The pick never grasped. The pad stopped 6.3 mm short of its IN waypoint, just outside the 5 mm tolerance, so the routine recovered before CLOSE.
   The same few-mm miss as the 3b branch (pad 5 to 8 mm from the beaker, fingers close on air). Cause not split yet; this episode has no FK split.
2. The orchestrator then reported the pick done without any grasp check. The pick's check is the gripper_closed event (src/orchestrator.py:55,
   CHECK_EVENT). It fires only at CLOSE, and CLOSE never ran, so no check decided. The segment is marked done when the routine reports done
   (src/orchestrator.py:365-368). So a pick with an empty hand passes, and the place runs on nothing.
   This is a bug in the orchestrator's completion logic, not a design choice; the place failure is a consequence.

## Not done
- FK split of the 6.3 mm IN miss (base estimate, arm tracking, beaker estimate), which the 3b pick-miss tools do. Needs the same wrapper on this episode.
- Fix for root cause 2 (a pick with no closed event must fail, not pass). Changes behaviour on failure paths; needs David's OK before a fix.
