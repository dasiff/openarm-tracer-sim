# Seed 2 (m10) dropped the beaker: diagnosis, the landing rule, seeds m11

Times are EST (VM clock minus 5 h). Branch hotplate-camera. No full suite, no push, no merge.

## Plain-language summary

**What happened in m10 seed 2.** The place's DOWN step did not end because the beaker reached the plate. It ended because the hand stopped moving in the air, and the code reads a stopped hand as "landed" (the "blocked cue"). The hand stopped because the safety filter was holding the arm back: the filter treated the forearm (link 6) as too close to the hotplate and kept pushing it out, which cancelled the downward motion. The arm therefore moved at only 0.001 to 0.013 m/s. The 0.04 m/s limit of the slow zone was never the binding limit. With "landed" declared, the plan's next step (OPEN) ran, and the hand opened 50 mm above the plate.

**Your Nov 30 rule was already in the code, but only half of it.** Both on main and on this branch, the rule "after a failed or timed-out DOWN, open only if the beaker touches the surface, otherwise retract still holding it" is built (in the recovery routine). The rule "DOWN ends only when the surface takes the weight" was built as two cues, the load cue and the blocked cue, and the blocked cue never asked whether the beaker touched anything.

**The change.** The blocked cue now counts only while the beaker touches the place surface (the test the recovery already used: the beaker's bottom within 10 mm of the plate top). No number, time limit, speed or margin was changed. Seeds 1 and 3 behave exactly as before. **Seed 2 now fails**: the hand stalled 52 mm above its waypoint, the recovery retracted still holding the beaker (as the rule says), but the held beaker was then dragged over the plate by the retract and home moves, slipped out of the grip during a second place attempt, and ended 112.7 mm from the plate centre, overhanging the plate edge by 47 mm. So the rule is followed and the drop from 50 mm no longer happens, but the underlying cause (the filter holding the forearm out of a wider hotplate margin) is untouched, and the run that used to "succeed" with a hard drop now fails honestly.

**Why the success check passed the dropped beaker.** It only judges the end state: beaker base inside the plate top minus a 10 mm margin, base height within 5 mm of the plate top, upright within 15 degrees, speed under 0.01 m/s, and the plan finished. In m10 seed 2 the beaker ended 20.5 mm and 10.5 mm off centre (allowed 65 mm), 0.1 mm below the plate top, 0.0 degrees tilted, at rest: all four held. How it got there (release height, impact speed, force) is not part of the check. I changed nothing in it. In m11 seed 2 it correctly returned FAILURE.

## Technical block

**Commits (branch hotplate-camera):** 83529ae3 (code, row M1087), 7bc75eaf (row M1088), this report's commit. The code change was built by a Haiku subagent from my brief; I read the diff (one function, two edits, no other file; the `deps/` entries in `git status` are pre-existing). Syntax checked.

**1. Diagnosis, from the saved run m10 seed 2** (`data/m7/m10_seed2`, log `data/logs/dec28/m7_m10_seed2.log`, filter record `data/safety_filter/plugin_runs/run_20261229_113914.npz`):
- DOWN started 85.04 s. Log: "place DOWN: LANDED at t=87.34 s, first cue: blocked (load cue at None, blocked cue at 87.34); live load 1.92 N (weighed 2.17 N); hand z 1.1346 m, target z 1.0850 m". The hand was 49.6 mm above its target; the load cue never fired (it needs a 70% drop).
- Code (before the change, `src/mpvi_modules.py`, function `landing_update`): blocked cue lines 439 to 443 (hand slower than 0.002 m/s, 3 mm above the commanded hand, 0.2 s; config `landing_block_speed_m_s`, `landing_block_gap_m`, `landing_block_dwell_s`, all PROPOSAL values), landed return lines 444 to 451, step advance line 620 to 622 (`if landed_now: advance = True`). The next step of the place plan is OPEN (`plan_place`, line 352: OVER, DOWN, OPEN, LIFT, BACK, HOME), so landing is the only gate before the hand opens. OPEN began at 87.35 s; the beaker base was 50.2 mm above its resting height; it hit the plate at 87.72 s at 0.769 m/s with a 71.2 N peak.
- Why the arm was slow (filter record, 84.0 to 87.4 s, 367 ticks): status KONG_PUSH on every tick; worst link left_link6 (the forearm) against the hotplate on 360 ticks; margin 74.5 mm (10 mm + 3 x 21.5 mm sd); the filter's gap for link6 fell from 62.4 mm to 17.4 mm, shortfall up to 59.8 mm; the executed joint step was 0.0003 to 0.0011 rad per tick while the source's checked step was 0.2 to 0.3 rad (the command running ahead of the arm). The wrist, hand and held beaker are exempt from the hotplate during the place, but the forearm is not (`src/safety_filter/surface_exemption.py` line 117 text: "exempt for the wrist, hand and held object"). The push is `src/safety_filter/kong_style.py` (`_push_pair`, `forearm_displacement` line 48), status name `src/safety_filter/resolver.py` line 27. The earlier p2 seed 2 had margin 52.0 mm, shortfall up to 34.6 mm, and was released 13.7 mm high; m10 had the wider zone because the restored bias term (M1086) makes the fused sd larger (21.5 mm).
- The filter's link6 gap (17 to 63 mm) is much smaller than the true link6 to hotplate distance my observer measured (minimum 89.3 mm); I did not find out why (possibly the filter's capsule model of the link and the estimated hotplate pose); not verified.
- Nov 30 rule on this path and on main: built in `recover()` (branch lines 506 to 510; main lines 499 to 503: `steps = [] if (held and not on_surface)`, with `beaker_on_place_surface()` at branch line 458, main 451) and as the landing cues (`landing_update`; main line 394, blocked cue line 432 ungated). So main has the same gap as the branch had. I did not change main.

**2. The change (M1087):** `src/mpvi_modules.py` `landing_update`: `blocked_now = ... and beaker_on_place_surface()` plus docstring and comment. PROVISIONAL choices: the blocked cue is gated, not switched off; the touch test uses the simulator's true beaker and plate heights (ORACLE, same function as the recovery). If no object is in the context the blocked cue can never fire (the load cue is unchanged).

**3. Seeds m11** (14:07 to 15:07 UTC = 9:07 to 10:07 am EST; folders `data/m7/m11_seed{1,2,3}`; release height = beaker base height above its resting height 1.0277 m when the OPEN step starts; speed = max beaker speed within 0.05 s before to 0.01 s after first plate contact):

| | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| outcome | SUCCESS | FAILURE | SUCCESS |
| place offset (m10) | 9.75 mm (9.75) | 112.67 mm (23.05) | 4.19 mm (4.19) |
| beaker on the plate | fully on, room x 30.4 / y 38.5 mm | overhangs by 47 mm | fully on, room x 36.3 / y 38.1 mm |
| height at release (m10) | 0.8 mm (0.8) | no release (hand never opened) (50.2) | 0.7 mm (0.7) |
| contact speed (m10) | 0.079 m/s (0.079) | 0.012 m/s, the dragged beaker at 98.64 s (0.769) | 0.013 m/s (0.005) |
| peak plate force (m10) | 5.78 N (5.78) | 39.97 N, the drag (71.22) | 1.01 N (1.01) |
| second hotplate track | no | no | no |
| peak memory | 6.05 GB | 6.12 GB | 6.11 GB |

Seed 2 sequence (log lines): STALL at 89.17 s ("the hand has stopped for 2.0 s, 52.0 mm from its waypoint, before a landing; 0 re-attempt(s) left"), recovery BACK, HOME (open skipped: beaker held, not on the surface), BACK began 89.17 s, HOME 92.03 s; beaker xy moved from (0.816, 0.667) to (0.946, 0.790) and its base height fell from 1.077 m to 1.022 m (plate top 1.0277 m) while being carried home, contact with the plate at 98.64 s; a second place began 104.11 s; the drop monitor fired at 107.24 s (finger opening 34.2 mm, held width 37.5 mm); the plan finished with step 3/3 failed; the recovery then opened the gripper on the plate. The second hotplate track check (`track_check.py`) is clean in all three: 0 looks exporting a track with under 100 looks, 0 looks over 3 sd.

**Test run after the change:** `landing_cue_test` exit 0, "4/4 cases passed" (25 min, 5.35 GB). Not run: the other tests that exercise the place (no full suite, as ordered).

**Not built / not changed:** the filter, the forearm exemption, the margin, the time limits, the success check, main. The speed check and the zone-speed problem are as before.

**Needs a decision:**
1. The root cause of the failed place is the filter holding the forearm out of the hotplate's margin during the place (margin 74.5 mm with the restored bias term). Options: exempt the forearm for the stack's surface during the place (the M1068 exemption now covers wrist, hand and held beaker only); put an sd allowance back in some other form; accept that seed 2 fails. Any of these is your decision.
2. Whether the retract after a stalled DOWN should go back along the way it came (BACK then HOME as built drags the held beaker over the plate in seed 2). I changed nothing there.
3. The blocked cue is gated, not removed (provisional); the touch test uses simulator truth.
4. Main has the same ungated blocked cue; I did not change main.
5. Throwaway scripts saved in `docs/reports/20261228_build_task2_data/`: `release_check.py` (release height, contact speed, force).
