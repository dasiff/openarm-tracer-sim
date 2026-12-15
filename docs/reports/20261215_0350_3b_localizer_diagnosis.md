# 3b localizer test 7/14: diagnosis (read-only), branch p3b-route-shape vs main 378298f

Worker item 2 of the Dec 14 run (David's decisions, item 2). Read-only: no change to src/, config or tests. Added one script, `experiments/route_follow_grasp_fk.py` (commit 2259a7d; reads an episode's `episode_log.csv`, runs `mj_forward` only). Not pushed, not merged.

## Headline

- The grasp fails on the branch because the hand ends the pick about 5 to 8 mm from the beaker. The fingers close on nothing, and the beaker is pushed 7 mm forward when the fingers close. Main ends the same pick within the 3 mm tolerance and grasps.
- The base's final pose differs from main's by about 0.2 deg of yaw and about 1 mm of position. At the hand (reach about 0.46 m) that is about 1.4 mm sideways. The pick has only about 1 to 2 mm of margin, so this is enough to flip it.
- The yaw comes from the creep-in S. The S was designed to end on the goal heading, but the branch's run ends 0.27 deg off the goal heading (main: about 0.1 deg). This is a real miss against the design, not only tolerance.
- The along-heading shortfall of 2.5 mm at the handoff is the other part of the pose error. A pivot alone does not remove it (see "Pivot fallback").
- Not proven: the localizer's own belief at the pick is not logged, and main's episode log was not kept, so main's pad-to-beaker offset is not measured. The cause is established only to the level of "the pick is marginal, and the branch's final pose is 0.17 deg and 1 mm worse than main's".

## Main vs branch (same test, same stance: x 1.0314, y 1.1156, heading -123.0 deg)

Sources: main `~/runs/dec14_queue/tests/loc_main_378298f/nav_pipeline_follow_localizer_test.out` (14/14, 3117 s); branch `data/logs/p3b/sims_20261214_1902/localizer.log` and its `keep_localizer/episode/episode_log.csv` (7/14). Both runs use `NAV_CFG["follow"] = True` set inside the test (main's config default is False; the test overrides it), so the difference is the route shape, the creep S and the back-off.

| quantity | main 378298f | branch p3b | note |
|---|---|---|---|
| creep-in start (x, y, yaw deg) | 1.144, 1.291, -123.0 (t 141.4 s) | 1.143, 1.293, -122.96 (t 59.5 s) | same start |
| creep-in duration | 141.8 to 153.0 s (11.2 s) | 59.5 to 71.1 s (11.6 s) | same |
| drive before creep | about 120 s | 38 s | different route; not the cause of the grasp |
| pose at pick (truth) | 1.032, 1.118, -122.9 | 1.0327, 1.1177, -122.73 | x about 0.5 to 1 mm, yaw 0.17 deg |
| final yaw error vs goal -123.0 | about +0.1 deg (from the .out, 0.1 deg resolution) | +0.27 deg (summary yaw_err 0.260) | the S leaves the yaw offset |
| along error at handoff | not logged on main | 2.5 mm short of the goal along heading; lateral 0.07 mm | from the branch summary |
| back-off | not on main | none (creep start lateral 3.4 mm, under 5 mm) | back-off not involved |
| IN move end (log) | reached, no "short" message (normal 3 mm tolerance) | "stopped 5.0 mm short of its waypoint, within the 5 mm stop tolerance: accepted" | the branch's IN is at the tolerance edge |
| CLOSE | gripper_closed PASS, pick holds | "empty grasp", finger travel 2.7 mm, beaker moved | |
| place | PASS, beaker 1 mm from hotplate centre | beaker 419 mm off hotplate (knocked over) | consequence of the empty grasp |

## What the FK check shows (branch episode, truth poses, `mj_forward` only)

Left pad centre minus beaker centre, in the base frame, at the end of the IN move (t 87.5 s, the joints match the command to about 1 mrad):

| t (s) | phase | along x (mm) | along y (mm) | z (mm) | 3-D distance (mm) | log finger force (N) |
|---|---|---|---|---|---|---|
| 71.2 | OVER | -100.3 | -68.2 | 93.1 | 152.8 | 0.022 |
| 84.4 | IN start | -103.6 | 58.0 | 54.4 | 130.6 | 0.022 |
| 86.5 | IN | -31.7 | 14.0 | 53.7 | 63.9 | 0.022 |
| 87.0 | IN | -11.3 | 7.5 | 53.9 | 55.5 | 0.043 |
| 87.5 | IN end | -6.0 | 5.2 | 54.3 | 54.9 (horizontal about 8) | 0.126 |
| 88.0 | IN end | -6.1 | 5.3 | 54.2 | 54.8 | 0.139 |
| 88.5 | CLOSE | -4.2 | 11.6 | 53.8 | 55.2 | 8.0 (closed) |

- The pad settles at (-6, +5) mm from the beaker centre before the close. The log's finger force rises from 0.02 to 0.14 N during the last 1 s of IN (a light touch before the close; the FK finds no hand contact at that time).
- At the close the beaker moved to 6.9 mm forward and 4.1 mm sideways (base frame), and the FK sees the left finger in contact with it. The fingers closed to 2.7 mm travel: an empty grasp.
- The clearance is small: the pads open to about 84 mm and the beaker is 71 mm across, so about 6.5 mm per side at the centre. A 5 to 8 mm error on one side leaves about 0 to 1.5 mm, so the fingers strike the beaker and push it.

Where the 8 mm comes from (estimate, not a full account):
- Base pose error at the pick, truth minus stance goal, in the base frame: about -2.5 mm along the heading (the 2.5 mm handoff shortfall) and about 0 mm sideways. The world offset is (+1.3, +2.1) mm.
- Yaw: 0.27 deg at a reach of 0.46 m moves the pad about 2.1 mm sideways. Main's 0.17 deg less yaw moves its pad about 1.4 mm less.
- The remaining 3 to 5 mm is the gap between the localizer's belief (which drives the IK targets) and the truth. The belief is not logged, so this part is not measured.

## Causal read

- Main and branch reach the same stance within about 1 mm and 0.2 deg, and both use the localizer. The only pose difference that matters is the yaw (0.17 deg, about 1.4 mm at the pad) plus about 0.5 to 1 mm in x. That is enough to move the pad from inside the 3 mm tolerance (main) to 5.0 mm short (branch), and the grasp is marginal.
- The branch's own 2d-truth pick (report docs/reports/20261214_2120_route_shape_follow_on.md) succeeded at (1.031, 1.120, -122.7). That pose is 2.8 mm to the right of the branch's pick pose and has the same 0.3 deg yaw error. So yaw alone does not fail the pick, and the localizer belief (not truth) is the other input. Neither can be separated without the belief log.
- The creep S is the step that moves the final yaw from about 0.0 (start) to +0.27 deg. Its design says it ends on the goal heading; the run shows it does not. This is the single change in the branch's follower that differs from main at the pick.

## Pivot fallback (David's allowance)

- The yaw part can be fixed by a final in-place turn to the goal heading. The follower's own in-place turns are accurate (the DRIVE arrival yaw error is 0.017 deg), so a pivot would remove the 0.27 deg. That is about 2 mm at the pad.
- The 2.5 mm shortfall along the heading is a translation. A pivot about the base centre does not move the base along its heading. A pivot about a point about 0.5 m away would, but that is not "slightly". The simpler fix for this part is a short straight correction after the turn, until the along error is under about 0.5 mm.
- So the diagnosis points partly to the fallback: "turn to the goal heading, then a straight correction", not a pivot alone.

## Fix options (nothing built)

A. Keep the creep S; correct its end heading so it lands on the goal heading (check the feed-forward and the fade so the integral of the yaw rate is zero), and add an along-distance target at the goal. Expected yaw error about 0.0 deg; along error near 0. Touches NAV-63.
B. Keep the S for the sideways error; then a final in-place turn to the goal heading and a straight correction to zero along error (David's fallback, adapted). Touches NAV-63 and adds a small final stage; the in-place turn is already in the follower.
C. Revert the creep for the handoff to main's creep (keep route shape and follow on). Main's creep gave about 0.1 deg. Lowest risk for the pick; does not fix the S.
D. Widen the pick margin (for example tighter IN approach or a second IN try). Not recommended: it changes the pick, not the follower, and the margin is still about 1 mm.

## Needs a decision

1. Which fix: A, B or C (above). The S's end heading (0.27 deg against the design's 0) is a fact from the run; choosing how to correct it changes the NAV-63 design.
2. Merge of p3b: per David's rule, the follower is implicated (main passes with the same test and stance), so do not merge until the fix is decided and the localizer test passes on the branch.
3. Confirming run (suggested, not run): one branch episode with the localizer's belief logged at the pick, to split the 3 to 5 mm belief gap from the pose error. About 25 min with the replay; needs a sim slot (CAP_GB=6, alone).

## What was run, and what was not

- Logs read: branch localizer.log and episode_log.csv; main's .out. No new episode was run.
- FK check: `experiments/route_follow_grasp_fk.py --episode data/logs/p3b/sims_20261214_1902/keep_localizer/episode --times 59.5,71.2,79.5,84.4,85.5,86.5,87.0,87.5,88.0,88.5,89.5 --json data/logs/p3b/grasp_fk_branch.json`, run through run_capped at CAP_GB=4 (peak RSS 2.2 GB), log `data/logs/p3b/grasp_fk_cap4_20261215_0331.log`.
- Killed or waiting attempts (no results): three earlier FK starts were not admitted or were stopped by me while waiting (logs `data/logs/p3b/grasp_fk_20261215_0318.log`, `grasp_fk_cap2_20261215_0340.log`, `grasp_fk_v2_20261215_0333.log`). The v2 run (adds approach and closing axes in the base frame) was not run, and its code change was reverted; the closing axis is therefore not identified. The result above does not depend on it.
- Not done: main's episode CSV (not kept on main, so main's pad offset is not measured); the localizer belief (not logged); the 2d-truth comparison is taken from the earlier report, not re-run.
