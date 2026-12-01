# Script feedback at release (M365): the scripted place takes its command from the measured arm

Date 2026-12-01. Code: commit 6a31552 (M365: release_feedback helper, the hook at the place's open, switch SCRIPT_RELEASE_FEEDBACK_CFG default on, the test, decision row M365). The control-loop release relax (M364) is unchanged. This report is documentation. Nothing pushed.

## What was built

On the tick the scripted place routine issues its gripper open, its own arm command is reset to the arm's measured joint angles (MinkArm.reset). Every later command starts from there: the lift, the back-off and home. The phase-start ramp is skipped for that one snap, so the first command after the open equals the measured joints exactly. Release only: the place's open. The recovery's open, the landing cues, the solver, the posture cost and the sag layer are unchanged.

## Part 2: when the gap opens (read-only, from the c341bc7 relax-OFF traces)

Gap = commanded hand height minus measured hand height (mm). Contact = first tick the beaker pushes on the hotplate (plate force above 0.05 N). The hold is set at landing (the place's DOWN move hands its measured pad pose to the solver). Cue times from the run logs.

| Stance | Contact (s) | Gap at contact | Landing cue | Landing / hold set (s) | Gap at landing | Open (s) | Gap at open | Built before landing (contact to landing) | Appeared when hold set (landing to open) |
|---|---|---|---|---|---|---|---|---|---|
| Forced failing (0.0775) | 72.83 | +5.92 mm | load cue, at 73.427 (blocked cue did not fire) | 73.43 | -13.03 mm | 73.73 | -9.28 mm | -18.95 mm | +3.75 mm |
| Default (pinned seed) | 67.11 | +10.97 mm | load cue, at 67.747 | 67.75 | -9.78 mm | 68.05 | -5.85 mm | -20.75 mm | +3.93 mm |

Reading. The gap is positive at first contact (the command is above the hand while the beaker meets the plate) and falls to about -10 to -13 mm at landing. Almost all of the fall (about 19 to 21 mm) happens between first contact and landing, while the commanded hand keeps descending at the creep speed into a beaker that has stopped. The load cue confirms the landing at the same moment the gap is at its lowest, so the cue does not see the gap. After the hold is set the command rises about 4 mm toward the measured hand, then stops about 6 to 9 mm below it, and that remainder is what the release drops.

## Part 3: the runs (feedback ON, relax ON; same settings as report c341bc7)

| Measure | Forced: c341bc7 relax ON | Forced: feedback + relax | Default: c341bc7 relax ON | Default: feedback + relax |
|---|---|---|---|---|
| Hand drop, landing to lowest after open (mm) | 6.00 (lowest 74.64 s) | **1.00** (lowest 73.80 s) | 3.50 (lowest 68.95 s) | **0.50** (lowest 68.11 s) |
| Command minus hand before open (mm) | -9.28 | -9.28 | -5.85 | -5.85 |
| Command minus hand at +0.1 s (mm) | +0.64 | +0.64 | +0.33 | +0.33 |
| Command minus hand at +1 s (mm) | +5.20 | +1.01 | +5.94 | +3.22 |
| Elbow excess torque before / +0.1 s / +1 s (N m) | -0.452 / +0.044 / +0.708 | -0.452 / +0.044 / +0.529 | -0.248 / +0.005 / +0.685 | -0.248 / +0.005 / +0.598 |
| Shoulder excess torque before / +0.1 s / +1 s (N m) | -0.036 / -0.004 / -0.028 | -0.036 / -0.004 / -0.050 | +0.089 / -0.003 / +0.075 | +0.089 / -0.003 / +0.072 |
| Beaker height change open to +1 s (mm) | +0.10 | +0.10 | -0.30 | -0.30 |
| Beaker xy change (mm) | 0.00 | 0.00 | 0.00 | 0.00 |
| Beaker tilt at open / +1 s (deg) | 0.66 / 0.01 | 0.66 / 0.01 | 0.96 / 0.02 | 0.96 / 0.02 |
| Relax ticks (left) and what ended it | 107 (73.73 to 74.44 s), different source command | 59 (73.73 to 73.80 s), different command: the routine's own next command, now from the measured arm | 107, different source command | 59, different command |
| Outcome | SUCCESS | SUCCESS | SUCCESS | SUCCESS |

What changed. The relax still holds the hand while it is on. The difference is what comes after: the routine's next command now starts from the measured arm, so when the relax ends the command is at the hand rather than 9 mm below it. The drop falls from 6.0 to 1.0 mm (forced) and from 3.5 to 0.5 mm (default). The +1 s command-to-hand gap also falls (+5.2 to +1.0 mm, +5.9 to +3.2 mm). The residual 1 mm and 0.5 mm are the hand settling after the open.

Note on the gap "before open" being unchanged: the script's reset runs at landing, but the open is caught while the hand holds (the source is paused), so the arm keeps receiving the held command until the release. The reset takes effect at the release, through the relax and the routine's next command.

## Tests

Part 3c: `experiments/script_release_feedback_test.py`, 7 checks, all pass. Checks: the command after the release equals the measured joints at the open; before the feedback the command is the stale one; the next solver step starts from the measured joints (under 1 mrad from them; the stale command was 26 mrad from them); the switch is on by default.

Part 3e (release, relax, grip and landing tests touched by this change), with the code at 6a31552:

| Test | Result |
|---|---|
| script_release_feedback_test | PASS ALL (7 checks) |
| release_relax_test | PASS ALL (14 checks) |
| open_catch_test | 12 of 12 |
| held_mass_ramp_test | PASS |
| grasp_lift_test | 4 of 4 |
| landing_cue_test | 4 of 4 cases |
| gripper_force_test (part 3d) | **FAIL 23 of 24**: "three closings measured (free beaker)": 1 closing measured. The same failing check as on c341bc7 and at the full suite. Not fixed (David decides). |

## Not done

- No fix to `gripper_force_test` (as the brief requires). Its stall is still caused by the release relax (see the c341bc7 report).
- The recovery's open is not changed (the feedback applies to the place only).
- The full suite was not run (the brief limits this task to the touched tests).
- Nothing pushed.

## Commits

- 6a31552: M365 release feedback, switch, test, decision row, suite-list entry.
- This report and the progress note (committed with it).
