# Demo attempt 1 (seed 20261216): why the grasp failed, and why the orchestrator was not told

Written for: David. Supersedes the shallow diagnosis in `20261215_1530_demo_attempt1_diagnosis.md`. Read-only: no code, config or baseline was changed.

Data: `ot-demo/data/demo_episodes/s20261216_rec_20261215_131224/` (episode/episode_log.csv, perception_log.csv, localizer_rows.json) and `ot-demo/data/logs/pdemo_s20261216_rec_20261215_131224.log`.

## Short answer

1. **The grasp failed because the pick aimed at the wrong place.** The beaker estimate used for the pick was 2.9 cm from where the beaker really stood. It was set at 146.8 s, when the camera had just stopped, and never corrected, because the perception only adds evidence from a new viewpoint and the camera never moved again. The hand reached the stale target (5–6 mm residual), the pad touched the beaker's side at 161.6 s and pushed it about 1.5–2 cm, and the hand stopped 6.3 mm short of its target at 166.2 s. The fingers never closed.
2. **The orchestrator was not told, for two reasons in the code:**
   - (a) The one re-attempt was spent on the stall. The re-attempt is only started in the next `step()` call, but `done()` is already true when the recovery's last step finishes. The orchestrator marked the pick done at about 177–178 s and moved to the place step. The re-attempt never ran (the log has no second `OVER (move)` line).
   - (b) The pick's completion check decides only on the `gripper_closed` event (`src/orchestrator.py:55`, decision at line 323). CLOSE never ran, so that event never came. The one check that did run, `gripper_opened` at 167.55 s, said FAIL ("beaker not held") but was logged only, because an opening is not the pick's decisive event (`src/orchestrator.py:333`).
3. **A re-attempt would not have fixed it.** The beaker estimate was frozen, so the re-plan would aim at the same stale point and miss again.

## Timeline (sim seconds, from the run log and logs)

| t (s) | Event |
|---|---|
| 146.8 | Perception: the old beaker spot is seen empty, a new sighting appears; the estimate moves from (1.0101, 0.7017) to (1.0105, 0.6334), sigma 1.96 cm, flag "moved". True beaker: (1.0000, 0.6600). |
| 147.6 | Base stops at the stance (0.9049, 1.1221, −123.6°). Camera stops moving (0.923, 1.041, 1.480) and never moves again. |
| 147.63 | Drive hand-over (segment 1 done). Localizer rows end here. |
| 147.64 | Pick starts: OVER → DOWN → IN → CLOSE → UP. IN target = the estimate at plan time. |
| 158.65 | IN starts (3.0 s planned). |
| 161.6 | Left-finger force rises 0.02 → 0.11 N; the beaker moves to (0.9975, 0.6586). Joint 1 reaches 0 and the hand contacts the beaker. |
| 162.0–164.1 | Beaker keeps moving to (0.9886, 0.6468); the hand slows. |
| 166.2 | STALL: hand stopped 2.0 s, 6.3 mm from its IN waypoint (5 mm tolerance). Routine: "0 re-attempt(s) left". |
| 166.55 | Recovery: OPEN → BACK → HOME. |
| 167.55 | `gripper_opened` check: FAIL "beaker not held: finger travel 44.5 mm, beaker 8 mm from pad centre" — logged only. |
| 177.14 | Recovery's last step (HOME joints) finishes. |
| 178.35 | Orchestrator: "segment 2/3 done". No grasp check. Place starts. |
| 180–183.5 | Place: OVER stall 119.5 mm from its waypoint; place check FAIL (beaker 0.198 m off in x); routine gives up. TIMEOUT. |

## Where the miss came from (error split at the stall, 166.2 s)

Numbers are for the stall. The base is measured from the episode log; the beaker and pad are from the perception log and a scratch forward-kinematics check (pad world = base ⊕ FK(joints); scratch script in the session scratchpad, not in the repo).

- **Base estimate error: 0.0 mm.** The localizer's pose at hand-over (147.63 s) equals the true base to 0.1 mm (x 0.9049, y 1.1221, yaw −123.58°). The base did not move after that. Its own sigma was 10.4 mm, so this run was lucky, not exact. The localizer does not log rows after hand-over, so this is checked at hand-over only.
- **Arm residual: 5–6 mm.** The pad stopped 6.3 mm from its IN target (5 mm tolerance). The scratch FK gives 5.4 mm from the pad to the stale estimate.
- **Beaker estimate error: 26–29 mm.** The estimate (1.0105, 0.6334) was 2.9 cm from the true beaker at 146.8 s and 2.6 cm at 166 s (dx 22 mm, dy −13 mm after the push). The IN target was this estimate.
- **Pad to the true beaker at the stall: about 20 mm** (scratch FK: 107 mm at 158.6 s, 19 mm at 162 s, 20 mm at 166 s). The hand was aimed at the stale point, so it ended about 20 mm from the real beaker, too far for the fingers to close on it.

So the main cause is the **beaker estimate** (about 26–29 mm). The arm residual (5–6 mm) and base (0 mm here) are small.

## Why the estimate stayed 2.9 cm off

`src/perception/fusion.py`:
- Evidence is added only when the camera view is new: turned more than `redraw_angle_deg` (10°) or moved more than `redraw_move_m` (0.3 m) from every view already used (lines 79–90, 152–162). Matching sightings still count (`n_sightings` rose from 163 to 290 over 147–172 s), but they add no position evidence.
- After 147.6 s the camera was still, so every later sighting was "same viewpoint" and changed nothing. The estimate stayed at the 146.8 s value.
- That single sighting carries the detector's steady offset for that viewpoint (`offset_px` 3 px sd, drawn once per viewpoint, `src/perception/detector.py:184–199`). The 2.9 cm error is about 1.5 sigma of the reported 1.96 cm, so the estimate was not out of its own error bars. It was just never refined.
- The "moved" rule (fusion lines 177–199) fired on the old spot's empty count (`moved_empty_sightings` 5) and moved the object to the new sighting. The old estimate (0.7017) was wrong, and the new one (0.6334) was 2.9 cm wrong.

Nothing made the robot look again before the pick. That is a design gap, not a bug in one line.

## What moved the beaker (161.6–162.0 s)

The episode log shows the left-finger force rising from 0.02 N to 0.11 N at 161.6 s, the same tick the beaker first moves (0.9975, 0.6586). The hand reached the stale IN target while the beaker's true position was about 2.7 cm off to the side, so the pad or finger pressed the beaker's side and pushed it about 1.5–2 cm. I have not dumped the contact list to confirm which geom touched it, so this is the most likely cause, not a checked one.

## Why the orchestrator was not told

Code path (`src/mpvi_modules.py` for the routine, `src/orchestrator.py` for the segment loop):

1. **STALL → fail()** (`mpvi_modules.py` around lines 262–273). The one re-attempt is used (`reattempts_left` 1 → 0). `resume_segment` is set to the pick, `error` is set to None, and `recover()` starts (OPEN → BACK → HOME). The log line "0 re-attempt(s) left" confirms this.
2. **The re-attempt is queued, not run.** `_begin(resume_segment)` runs only in the next `step()` call, when `i >= len(steps)` and `error is None` (`mpvi_modules.py` around line 658). `done()` (around lines 683–684) does not check `resume_segment`. So as soon as the recovery's last step finishes (177.14 s), `done()` is true.
3. **The orchestrator takes `done()`** after the same tick's `step()` (`src/orchestrator.py:365`) and marks the pick "done" (log: 178.35 s). It advances to the place. The re-attempt is dropped without any message.
4. **No grasp check ever decided.** The pick's check is decisive only on `gripper_closed` (`src/orchestrator.py:55`, decision at 323). CLOSE never ran, so no decisive check ran. The `gripper_opened` event that did fire during recovery was logged only (line 333), so the orchestrator did receive the "not held" FAIL and recorded it, but did not act on it.

Step 2 is shown by the log: there is no second `OVER (move)` line after the recovery. I have not reproduced it in a unit test; the log is direct evidence and the code order is consistent with it.

## Would the re-attempt have helped?

No, not as it stands. The re-plan reads `world.object_pose('beaker')`, which was the same frozen estimate, so it would have aimed at the same point. Only a fresh estimate (a new viewpoint, or a held-object check) changes the target.

## Video and copy

- Attempt 1's full video is `ot-demo/data/demo_videos/demo_seed20261216_TIMEOUT.mp4` (20.1 MB, complete).
- "Connection refused" on `127.0.0.1:2222`: the VM's SSH server is listening on guest port 22 (checked: `ss -ltn` shows 0.0.0.0:22 and [::]:22, sshd active). So the host port 2222 is not forwarded. Fix on the host side: VirtualBox → VM settings → Network → Adapter 1 → Advanced → Port Forwarding, add TCP, host port 2222, guest port 22 (leave the host IP blank). Then `scp -P 2222 vboxuser@127.0.0.1:/home/vboxuser/projects/ot-demo/data/demo_videos/demo_seed20261216_TIMEOUT.mp4 ~/Desktop/`. If the 20 MB file is still too big to preview, a smaller copy can be made; or set up a VirtualBox shared folder.

## Fix options (not done; need David's decision)

- **A. Make done() respect a pending re-attempt, and make a pick without a grasp check fail.** Small change in `mpvi_modules.py` (done() also false while `resume_segment` is set) and `orchestrator.py` (a pick segment with no CLOSE/gripper_closed check fails at its end). Stops this exact false pass. Does not fix the wrong target.
- **B. Refresh the beaker estimate before the pick** (move the camera or re-sight from a new viewpoint before OVER). Fixes the stale target; costs time and changes the perception behaviour, so it touches the decided viewpoint rules (M479/M752).
- **C. Hand the pick a fresh target at the hand-off** (recompute IN from the current estimate, not the plan-time one). Helps only if the estimate changes; here it did not, so on its own it would not have fixed this run.
- The position-tolerance question (5 mm) is separate and was not changed.

A and B are the minimum for "the robot arrives at the exact position and never passes without a grasp". Both touch decided behaviour, so they wait for David.

## Numbers (for the record)

- Base error at hand-over: 0.0 mm (base sd 10.4 mm).
- Pad residual at IN stall: 6.3 mm (tolerance 5 mm); scratch FK pad to stale estimate 5.4 mm.
- Beaker estimate error: 28.6 mm at 158.6 s, 25.7 mm at 166 s (est 1.0105, 0.6334; truth 1.0000, 0.6600 → 0.9886, 0.6466).
- Estimate sigma: 19.6 mm (fresh single-viewpoint sigma, 146.8 s on).
- Beaker push: 161.6–162.0 s, about 1.5–2 cm.
- Pad to true beaker at stall: about 20 mm (FK).
- Finger travel at OPEN: 44.5 mm (fingers never closed).
- Re-attempts: 1 allowed, 1 used at the pick stall (166.2 s), 0 left; no re-plan ran.
- Pick done (orchestrator): 178.35 s, no grasp check.
- Place check FAIL: 183.52 s, beaker 0.1976 m off in x.

## Not checked yet

- The geom that touched the beaker at 161.6 s (contact list not dumped).
- A unit reproduction of the done()-before-resume order (the log is direct evidence; a test would confirm it).
- Localizer rows after hand-over (not logged by the run; base checked at hand-over only).

## Correction (2026-12-15, after David's answers)

Point 2b above is incomplete. The pick never had a decisive check by design, not only because CLOSE never ran. The plan's check tag (`src/mpvi_postprocess.py:100`, the paper's per-unit rule) puts the check only on the last manipulation step of a unit, here the place. The pick (segment 2) is followed by the place (segment 3), so its tag is False. Even a `gripper_closed` event would have been logged only.

Decision (David, 2026-12-15, row M860): a success check runs at the end of every pick and every place and decides. The gripper events are logged only. A failed check goes to the scripted routine (re-attempt, then give up). The check may read the sim's truth (the no-peeking rule: success checks only; robot decisions may not). Also `done()` now waits while a re-attempt is pending (`src/mpvi_modules.py`). Status and test results: docs/progress.md.
