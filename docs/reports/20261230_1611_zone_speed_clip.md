# Zone speed limit clipped on the sent step (branch backout-lift, row M1101/M1102)

Written for: David (decision-maker on the planner and safety filter). Times are EST.

## Plain summary

The 0.04 m/s slow-down near a surface used to be only a *target* for a smooth speed ramp. The ramp started from the arm's measured speed when the arm was faster, so the command could stay above 0.04 m/s (row M1099). I changed it as you approved: the step actually sent to the arm is now clipped, the same way the hand speed cap is, so no part inside the margin is asked to move faster than 0.04 m/s. The speed is checked on the fastest part inside the margin (wrist, hand, fingers, the two forearm links and the held beaker), not only on the tool point. Where and when the limit applies is unchanged. No new number was added (the limit is still 0.04 m/s). No test was changed or deleted; one new test was added.

What happened on seed 2 with normal settings (tag m22): the run succeeds (place offset 9.51 mm; the run before the change, m19, had 8.4 mm). **The requested speed of every part is now at the limit (0.040 m/s) inside the margin, where before it reached 0.063 to 0.103 m/s.** The ACTUAL speed in the simulator still goes above 0.04 m/s, but less: the wrist 0.057 (was 0.066), the hand 0.075 (was 0.125), the held beaker 0.090 (was 0.115). The reason is that the arm trails the sent target by a few millimetres after being slowed, then catches up faster than the target moves (measured: tracking error shrinks from 9.6 mm to 2.5 mm while the hand moves at 0.075 m/s and the sent target at 0.040). Clipping the sent step cannot remove this; it needs a different design (decision below). The lowering takes about 0.3 s longer (place lowering phase 1.8 s against 1.5 s), the whole plan finishes 0.2 s later.

## Technical block

**Commits (branch backout-lift, worktree ~/projects/ot-backout-lift, not merged, not pushed):** c94a565c (change, test, rows M1101, progress), 34850eab (time fix); results/report commit follows this file.

**Files changed:** src/safety_filter/braking.py (`_clip_to_zone`, `step(zone_limit, zone_displacement_fn)`, `process(zone_displacement_fn)`, profile re-sync after a clip), src/safety_filter/surface_exemption.py (`limit_parts`, `shape_points`), src/safety_filter_plugin.py (`zone_displacement` closure, passed through `ctx`), experiments/safety_filter_zone_clip_test.py (new), experiments/run_tests.sh (+1 line), docs (decisions M1101/M1102, design plan, progress, this report, docs/reports/20261230_zone_clip_data/). `git diff --name-only` showed only the three source files before the commit; no existing test or expected value changed.

**Tests run (raw results in data/logs/zoneclip_t_*.log, summary data/logs/zoneclip_targeted_summary.txt; all exit 0 except one):** safety_filter_zone_clip_test 14/14 (new), neighbours, braking_b/c/d/e/f/g/h/i, braking_rest_latch, plugin, step_limit, estimated_margin, release_reversal, held_identity, structure, backout_clearance (27/27): exit 0. safety_filter_braking_test: exit 1, one failed check "look-ahead: released when the command moves away, then speeds up on the S-curve (v 0.004555, a 0.073333)", the known failure; identical numbers on unmodified main. No full suite.

**Seed 2, normal settings, m22 vs m19 (inside the 74.5 mm margin; requested = the step the filter sent, from the recording; actual = true simulator speed; m/s):**

| part | requested m19 | requested m22 | actual m19 | actual m22 | time actual > 0.04 (m19 / m22), s | distance above (m19 / m22), mm |
|---|---|---|---|---|---|---|
| wrist (link 7) | 0.063 | 0.040 | 0.066 | 0.057 | 0.51 / 0.35 | 30.3 / 17.2 |
| hand (palm) | 0.103 | 0.040 | 0.125 | 0.075 | 1.84 / 1.25 | 112.5 / 68.9 |
| fingers (closing/opening NOT covered) | 0.113 | 0.040 | 0.558 (closing) | 0.182 (opening at release) | 3.20 / 2.61 | 202.0 / 133.2 |
| forearm link 5 | 0.061 | 0.039 | 0.045 | 0.031 | 0.13 / 0.00 | 5.8 / 0.0 |
| forearm link 6 | 0.060 | 0.039 | 0.064 | 0.044 | 0.16 / 0.08 | 9.1 / 3.5 |
| held beaker (centre) | 0.084 | 0.040 | 0.115 | 0.090 | 1.57 / 1.63 | 100.4 / 92.9 |
| held beaker (axis ends) | 0.084 | 0.041 | 0.115 | 0.090 | same | same |

Times and distances are summed over both entries (pick and place). Seconds from entering until the actual speed was last above 0.04: palm 5.04 and 3.33 (m22; 4.91 and 3.01 in m19), wrist 3.04 (2.75), held beaker 2.05 and 6.35 (1.68 and 5.79). Per-interval detail: docs/reports/20261230_zone_clip_data/m22_zone_speeds.txt and m19_zone_speeds.txt (script zone_speeds.py in the same folder). In m22 the filter limit was 0.040 for all rows I inspected in the exceedance windows (73.2 to 73.8 s pick lift, 82.1 to 82.4 s place lowering): the clip was active there.

**Run:** SUCCESS, place offset 9.51 mm (m19 8.4 mm); hotplate moved 0.022 mm, tilt 0.020 deg (m19 0.022 mm, 0.017 deg); beaker-bench contact max 2.16 N (m19 2.98 N). Filter status counts (rows): m22 PASS 4097, KONG_PUSH 2443, STEP_SHORTENED 1278 of 7818; m19 4295 / 2294 / 1174 of 7763.

**Timing:** place lowering phase (episode log) m19 82.10 to 83.60 s = 1.5 s, m22 81.50 to 83.30 s = 1.8 s (+0.3 s); beaker enters the margin at 78.0 s in both and first touches the plate at 83.13 s (m19) and 82.89 s (m22); pick lift phase 70.8 to 76.7 s (m19) and 71.0 to 75.8 s (m22); plan done 100.9 s (m19), 101.1 s (m22). Run time 18.9 min, peak memory not rechecked.

**Not built:** finger closing and settling after release (as ordered); clipping on the pedestal or base motion (not part of the arm step); a bound on actual speed (see below).

**Needs a decision (David):**
1. Actual speed still exceeds 0.04 m/s (0.057 wrist, 0.075 hand, 0.090 held beaker) because the arm trails the sent target by up to 9.6 mm and catches up. Options: (a) accept (sent step is bounded); (b) subtract the tracking lag from the allowed step (clip so that target speed + catch-up of the measured error stays at 0.04; needs a rule and maybe a number); (c) start the step from the measured pose (the measured-start trial of M1093 failed earlier because the arm was throttled).
2. Part speed uses reference points only (capsule end points, cylinder centre; the held beaker by its centre). The held beaker's axis ends moved 0.041 m/s at one time, a 2.5 % overshoot; using axis ends in the clip would remove that.
3. Neighbours use a smaller part class set (SURFACE_EXEMPT_PARTS) than stack surfaces (SURFACE_STACK_EXEMPT_PARTS); limit_parts follows the same split.
4. With `shape_free_motion` False the free-motion branch would bypass the clip (default True, so inactive).
5. Earlier open items: push of main still needs David to run `git push origin main`; HOME blocked by the wrist-torso pair with the beaker held (forced-failure case m21); the look routine moves the arm home unchecked.

**Taste and design decisions I made (alternatives considered):**
1. Clip by scaling the joint step (like scale_step); alternatives: lower only the ramp target (what existed), or clip per joint speed.
2. "Parts inside the margin" = exempt parts whose gap to an active surface or neighbour is below its zone this call (`limit_parts`); alternatives: all parts of the arm whenever any is inside, or only the tool point.
3. Part speed = largest displacement of reference points over the tick; alternatives: every surface point, or the closest point to the surface.
4. Fingers fixed at the sensed value in the displacement (finger closing not counted); alternative: include requested finger motion.
5. After a clip the profile is set to the speed really sent; alternative: leave the ramp state untouched (it could jump on release).
6. Analysis "inside the margin" uses true distance to the hotplate (observer), zone 74.5 mm (0.01 m + 3 sd of the estimate); alternative: the filter's own estimated zone.
7. Requested speed for the held beaker: sent hand motion applied rigidly to the held axis recorded at the previous tick.
