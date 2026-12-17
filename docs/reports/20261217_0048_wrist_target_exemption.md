# Wrist target exemption (M864): seed 3 true base

Written for: David (decision needed in section 4).

## 1. What was asked

David, 2026-12-17: "when the wrist needs to approach the beaker for a grasp the filter shouldnt keep the wrist from the beaker."

The M384 note had kept link 7 (the wrist) out of the target-object exemption. M864 reverses that for the wrist only.

## 2. What changed (commit 0501d51a)

- `src/safety_filter/touch.py` `TARGET_PARTS`: `("palm", "finger")` becomes `("palm", "finger", "link7")`. While a hand's target object is set, its link 7 gets no margin and no push against that object, the same as the palm and fingers.
- `experiments/safety_filter_touch_test.py` `target_exemption()`: five checks. The target arm's wrist is exempt; the target arm's palm is exempt (M384); the wrist is checked against another object; the other arm's wrist is checked against the target; the target arm's forearm (link 5) is still checked.
- `docs/mpvi_decisions.md` row M864 (amends M384).
- Touch test: exit 0.

Not changed: forearm (links 5 and 6) against the target; the other arm against the target; every other object's margin; the exemption end (place OPEN, skill end or fail).

## 3. Result: seed 3, true base (run_20261217_003438)

Command: `CAP_GB=5 bash experiments/run_capped.sh data/logs/pick_end_20261215/seed3_wrist_20261217_0033.log .venv/bin/python experiments/pipeline_pick_place_run.py --seed 3 --out data/pick_end_20261215/s3_wrist --perception` (exit 1, outcome TIMEOUT).

- The wrist no longer holds the beaker. Before (run_20261216_213221): `beaker | left_link7_1` KONG_PUSH from 86 s, gap 19.5 mm, IN stalled 12.7 mm short. Now: no `beaker | left_link7_1` pair at all.
- The pick now stops earlier, in DOWN. Routine log: "STALL: DOWN (pick): the hand has stopped for 2.0 s, 44.3 mm from its waypoint" (DOWN started at 75.91 s). The routine then gave up, the beaker was not held (finger travel 43.9 mm), and the place failed because the beaker was on the bench (offset 352 mm).
- The stopping pair is `bench_top | left_link5_2` (forearm), at 13.8 mm, HOLD from 81.6 s, 897 samples between 77.6 s and 83.6 s. The filter does push: KONG_PUSH runs 77.7–81.1 s and moves the left arm 0.44 rad (joint 1) and 0.55 rad (elbow) away from the raw command at 79.7 s. But the remaining shortfall is still 30–70 mm, and after the push the shape re-check (SF-35, pass line stop_m = 0.5 mm) fails. The filter then holds (HOLD SHAPE_RECHECK, 81.1–83.6 s). So the push tries and fails; the 13.8 mm gap is where the hold leaves the arm, not a designed stop. (Corrects the earlier wording "work-surface push-stop".)
- The same bench-top hold occurs in the previous run at 78–82 s (13.8 mm). The old run then reached IN, so this forearm hold is not new. It was hidden by the wrist hold that came later.
- After the wrist is free, the forearm and link 6 come close to the beaker (`beaker | left_link5_2` min 44.9 mm, `beaker | left_link6` min 56.2 mm). These are not stops: the filter does not hold the beaker away from them.

Conclusion: M864 does what was asked for the wrist. It does not make seed 3 succeed. The seed-3 blocker is now the forearm against the bench top during the DOWN move.

## 4. Decision needed (David)

The forearm must stay about 14 mm above the bench top to reach the beaker from the current stance and posture. Options, none chosen:

1. Posture or stance: change the arm posture or the stance search so the forearm does not come down to the bench top on the grasp (a stance/posture change; affects the stance pipeline).
2. Why the forearm push fails: the push moves the arm by 25–30 degrees but the shortfall stays at 30 mm, so the SF-35 re-check holds. Find out whether the pushed pose lifts the forearm at all (forward kinematics of the pushed vs raw pose), and whether a joint limit or the solver stops it. This is a diagnosis, not yet a decision.
3. The DOWN waypoint: the routine's DOWN target is below what the forearm can reach with the filter's stop. Change the waypoint height (routine, M-row).
4. Also exempt the forearm (links 5 and 6) from the target object, as the wrist now is. This would extend M864 beyond what was asked. Note the forearm is not in contact with the beaker, so this option would not fix the DOWN stop.

I have not chosen one because it is a posture, stance or touch-rule decision.

## 5. Seeds 1 and 2 (regression check)

Queued in tmux `seed12_wrist` (sequential, CAP_GB=5), logs `data/logs/pick_end_20261215/seed{1,2}_wrist_20261217_0100.log`, outputs `data/pick_end_20261215/s{1,2}_wrist`. Results: see section 6.

## 6. Results of seeds 1 and 2

Both ran with M864 (sequential, CAP_GB=5, queue `data/logs/pick_end_20261215/queue_wrist_20261217_0100.sh`, done marker written).

| seed | before M864 (true base) | with M864 | place offset |
|---|---|---|---|
| 1 | SUCCESS, place 4.8 mm | SUCCESS (exit 0) | 1.65 mm |
| 2 | TIMEOUT, IN stalled 6.7 mm | SUCCESS (exit 0) | 5.75 mm |
| 3 | TIMEOUT, IN stalled 12.7 mm | TIMEOUT, DOWN stalled 44.3 mm (forearm vs bench top) | n/a |

Seed 1 is not a regression; its place is closer. Seed 2 now completes the pick and place. Seed 3 still needs the decision in section 4.

## 7. Not done

- Baselines: the bench scenarios (manual, teleop, policy) cannot reach M864, because only the scripted pick and place routine sets a target object (grep: `src/mpvi_modules.py`, `src/commands.py`, `src/control_loop.py`, `src/safety_filter_plugin.py`). Not byte-checked by running.
- Nothing pushed. M864 is not a complete fix while seed 3 times out.

## 8. Forearm height check (forward kinematics, seed 3, run_20261217_003438)

Script (scratch, not in repo): `/tmp/claude-1000/s/470487883653/scratchpad/forearm_fk.py`. It sets the base, pedestal and the left arm joints from the recording and reads the lowest point of the left link 5 and 6 geoms. The bench top (`bench_top`) is read after forward kinematics. The gap is an approximate MuJoCo geom bound, not the filter's own shapes, so compare the rows with each other rather than with the filter's 13.8 mm.

| t (s) | raw command (lowest forearm z, gap to bench) | filtered (sent) | measured |
|---|---|---|---|
| 79.7 | 0.948 m, -11.7 mm | 1.039 m, 78.7 mm | 1.040 m, 79.7 mm |
| 80.5 | 0.948 m, -11.8 mm | 1.020 m, 60.0 mm | 1.023 m, 62.6 mm |
| 81.5 | 0.948 m, -11.8 mm | 0.986 m, 26.3 mm | 0.986 m, 26.4 mm |
| 82.5 | 0.948 m, -11.8 mm | 0.986 m, 26.3 mm | 0.986 m, 26.3 mm |

No left arm joint is at its limit at these poses.

Reading: the push lifts the forearm. Against the raw command (which would sink the forearm into the bench in this geometry), the filtered pose is about 38 mm higher at 81.5 s. The measured arm follows the filtered command.

Open: the filter's shortfall after the push is 30 mm, while the pose it holds has a 13.8 mm gap in the filter's own shapes. The shortfall is measured against the gap at the last sent pose (src/safety_filter/tick.py:463, g0 = gap at self.last). The held pose and the last sent pose have the same gap here (26 mm in this check), so the 30 mm does not come from the held pose. The SF-35 re-check is run on the pushed pose, which HOLD does not send. That is the next thing to check.
