# Camera-head: status of David's decisions, the 30-layout stop, and the 7 full-check regressions

Written for: David (decisions on the bracket clearance and the head's occlusion). Branch camera-head, sim only. Nothing merged or pushed.

## 1. The 30-layout batch: stopped, results void

- Chain (tmux `layouts30_camhead`, PID 93705), its runner (PID 95794) and the layout-4 episode group (PGID 97317) were stopped at about 00:4x on 2026-12-08, by David's instruction. Nothing from the batch is running. The other session's harness suite (tmux `aa62suite2`) was not touched.
- Results written before the stop (folder `~/runs/layouts30_camhead`): layout 00 PLAN_FAILED, 01 PLAN_FAILED, 02 no_stance, 03 PLAN_FAILED. Layout 04 was cut off and has no result.
- All of it is marked void in `~/runs/layouts30_camhead/VOID.txt`: pre-fix camera-head build (code 4da1e74; head layout not final; full check 24 of 31), 4 GB cap. Kept as a record, not to be used. Not restarted.

## 2. The four decisions, item by item

| | Status | Commit | Evidence |
|---|---|---|---|
| a. Bracket clears shoulder mounts and both arms by at least 30 mm, home pose and full joint ranges | **PARTLY DONE** | d82b299 (layout), 4da1e74 (report) | Home pose: met. Smallest gap 41.5 mm (bracket plate vs left_link5_1). Full ranges: NOT met (table below). |
| b. Head like a normal pan-tilt unit; largest bracket/head pixel fraction over the sweep, 0 at the working pose | **DONE** (layout); the sweep is reported below | d82b299 | Pan servo below the pivot, yoke on the -y side, tilt servo beside the camera on the +y side. Working pose: 0 px. Largest: 16.1 % at pan -90, tilt -65. Servos: 0 px at every setting. |
| c. head.py encoder reads through the sensors door; four_doors_guard_test | **DONE** | d82b299 (M452) | `experiments/four_doors_guard_test.py` run now: exit 0, both checks PASS. head.py reads only through `robot_sensors.joint_angles` and `scratch_state`. |
| d. Episode monitor phase source fixed | **DONE in code, not re-run** | a8f620a (dict fix), d82b299 (M453: phase from episode_log.csv by sim time), 4da1e74 (DRIVE match) | The monitor joins phases by `searchsorted` on sim time and matches "DRIVE" in the phase name. The saved monitor summary predates the fix and still shows 0.0 lean; a new monitor run is needed to confirm. |

**a, the clearance numbers** (`/tmp/claude-1000/s/101520860311/scratchpad/bracket_eval_v2.txt`; the search evaluates one design over the arms' full joint ranges, the head parts at pan 0 and tilt 50 only):

| part | worst gap, mm | nearest arm shape | closest point on the part (torso frame, m) |
|---|---|---|---|
| head_bracket_upright | **-65.4** (penetrates) | left_link4 | (-0.215, 0.005, 0.907) |
| head_pan_servo | -43.2 | left_link5_2 | (-0.206, -0.020, 0.924) |
| head_pan_yoke | -32.5 | left_palm_2 | (-0.155, -0.052, 1.024) |
| head_tilt_servo | +26.2 | left_link5_1 | (-0.166, 0.047, 0.969) |
| head_bracket_plate | +46.0 | left_link5_1 | (-0.166, -0.010, 0.778) |

Worst arm poses: left [-49, -190, -74, 48, 75, 6, -85] deg; right [44, 94, -90, 68, 27, 40, 10] deg.

Why a is not done: the parts that fail sit 0.05 to 0.10 m from the optical centre (the pivot), and the arms reach that neighbourhood within their model joint limits (the worst left pose has joint 2 at -190 deg). I did not run a placement search: the optical centre and tilt axis are fixed, so the remaining levers are the arms' joint limits behind the torso or the pivot itself, and both are your decisions. I can run a placement search if you want it anyway.

**b, the sweep** (`docs/reports/camera_head_images/occlusion_grid.json`; exact projection of each box's corners, M454; 19 pan values -90..+90 in 10 deg steps by 9 tilt values +10, 0, -10 ... -60, -65, David's sign: 171 settings):
- Working pose (pan 0, tilt 50 down): head and bracket 0 px.
- Largest: 16.1 % of the image (37,057 px) at pan -90, tilt -65: bracket upright 32,558 px, bracket plate 10,032 px. Pan 90 gives the same, mirrored.
- Pan servo, yoke, tilt servo: 0 px at every setting.
- 42 of 171 settings have any head pixel.

## 3. The seven full-check regressions (camera-head vs 69fccf5)

Base tree: 31 of 31 pass. Camera-head tree: 24 of 31. Log lines below are from `data/logs/camhead/full_check_camhead_20261208_0003.log` and `full_check_base.log`.

**Key finding: five of the seven are cascades of one failure.** The full check stops at its first failing item. The TASK stance fails occlusion, so the IK checks never run on the camera-head tree. The diagnostics below ran the IK group alone, skipping the occlusion gate.

| # | Check | Kind | Cause and evidence |
|---|---|---|---|
| 1 | The stance of TASK_CFG passes the full check | **REAL VIEWPOINT EFFECT** | Hotplate hidden **42.2 %** at pedestal 0.175 (limit 40 %; 0.155 gives 35.0 %, 0.135 gives 27.9 %). **85 %** of the hidden hotplate pixels (1849 of 2168) belong to the robot's own torso, `openarm_body_link0`. The base tree hides 6.0 % at the same height, from the fingers and hand. Beaker hidden 21.6 % (limit 40 %; base 0 %), from the left arm: right finger 127 px, link7 83 px, hand 30 px. Visible fraction at 0.175: hotplate base 94.0 % vs camera-head 57.8 %; beaker base 100 % vs camera-head 78.4 %. Arms' share of the image 9.2 % (base) vs 18.0 % (camera-head). The head is not the cause: 3 px of the hotplate (`head_tilt`), and no head pixels at the working pose. |
| 2 | All 9 error-budget stances solved | **CASCADE of 1** | The IK never ran (`ik` list empty). IK group alone on the TASK points: 9 of 9 stances OK. |
| 3 | Scratch copy: state bit-identical | **EXPECTED (bytes) + CASCADE of 1 (ok flag)** | 1624 bytes vs base 1592: difference **32 bytes = 2 head joints x (position + velocity) x 8 bytes**. The state is bit-identical before and after (diagnostic: True). The check's `ok` is False from item 1. |
| 4 | Task points behind and beside the box fail on IK by name | **CASCADE of 1** | Reason is `['occlusion']` (stance level), not IK. IK alone: 3 cm behind FAIL, 6 cm right FAIL, as the check expects. |
| 5 | Control: with the box's collision off, the same points pass | **HEAD COLLISION** (not the bracket, not the box alone) | IK alone, box collision off: still FAIL for 3 cm behind and 6 cm right. Bracket geoms off: no change. Camera body off: no change. Head pan and tilt geoms off: still FAIL (the control's assumption does not hold). The 3 cm and 6 cm right points clear only when the box and head geoms are off together. That combined run also switched off two furniture bodies, so it is not a clean result. |
| 6 | Pad point at the box's centre passes | **HEAD COLLISION** | IK alone: FAIL. Clears when the head pan and tilt geoms (`head_pan`, `head_tilt`) are off. Base (no head): OK. The point lies inside the head's pan and tilt parts; an arm cannot reach it. |
| 7 | With the objects removed, the answer is the first one (memory) | **CASCADE of 1** | The cache works: first, second and `objects=[]` calls all return `cached: True` with the same key (diagnostic). The check also requires `ok`, which is False from item 1. |

Pair-level names for items 5 and 6 were not extracted: the diagnostic names the bodies, not the contact pairs.

**Memory check (peak memory).** Base: 4772 MB at the end of the full run; 4371 MB at the "memory use reported" line. Camera-head: 3880 MB and 3107 MB. Diagnostic peaks: after load, base 2243 MB and camera-head 2238 MB (same); after the TASK stance check, base 3637 MB and camera-head 2368 MB. Why: the base TASK check runs the 9-stance IK, which adds about 1.4 GB at its peak. The camera-head check stops at occlusion before the IK. This is the early stop, not a leak. TASK stance time: base 23.0 s, camera-head 7.7 s, for the same reason.

## 4. What the regressions mean

- The occlusion failure (item 1) is a real effect of moving the camera 0.20 m back and 0.10 m up: from the new viewpoint, the robot's own torso covers most of the hotplate at pedestal 0.175. Fixing it is a layout or occlusion-limit decision (for example, the camera's height or the torso's shape), so I have not changed anything.
- Items 5 and 6 show the head's pan and tilt parts sit where the arms' hands must go to reach the camera's centre. That is consistent with the head occupying that space.
- Everything else is downstream of item 1. Once the stance passes occlusion, the IK and the box checks need re-running on the camera-head tree.

## 5. Not changed in this step

Nothing was changed except the two decision statuses, the progress log, and this report. No tests were rewritten. The 30-layout batch is stopped and marked void.

## 6. Open decisions for David

1. Item a: accept the full-range clearance as not met, or change the arms' joint limits behind the torso, or move the pivot. A placement search is available if you want it.
2. Item 1: the torso blocks 42 % of the hotplate at pedestal 0.175. Camera height, torso shape, or the occlusion limit: which?
3. Items 5 and 6: the box-centre test point is inside the head. Should the head's pan and tilt parts be kept out of that point, or should the test's expectation change?
4. The head's clearance numbers are at pan 0 and tilt 50 only. Should the search also cover the head's pan and tilt range?

## 7. Files

- Logs: `data/logs/camhead/full_check_camhead_20261208_0003.log`, `data/logs/camhead/full_check_base.log`, `data/logs/camhead/regress_diag_camhead_20261208_0051.log`, `data/logs/camhead/regress_diag_base_20261208_0052.log`, `data/logs/camhead/regress_ik_camhead_0053.log`, `data/logs/camhead/regress_ik_base_0054.log`, `data/logs/camhead/regress_ctrl_camhead_0055.log`, `data/logs/camhead/regress_ctrl2_camhead_0056.log`.
- Diagnostic scripts (read-only): `data/logs/camhead/diag/regress_diag.py`, `regress_ik.py`, `regress_ctrl.py`.
- Void batch: `~/runs/layouts30_camhead/VOID.txt`.
