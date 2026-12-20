# Checkpoint 2 status and checkpoint 1 explanation summary (2026-12-20, 23:20)

## Checkpoint 2: FAILED on one criterion (verifier table, branch overnight-2-step2)
Seeds 1-3 (switches off, merged line): all SUCCESS, end at the plan end, no idle timeouts, end-of-run report written.
Seed 1: 103.61 s, place 1.78 mm, beaker report error 25.97 mm = 2.78 sd. Seed 2: 120.36 s, place 74.15 mm, 26.77 mm = 2.84 sd. Seed 3 (cp2d, run after the disk was freed): 113.54 s, place 7.23 mm, 32.49 mm = 3.34 sd, not flagged -> FAIL (criterion: within 3 sd or flagged).
12 of 12 pure forced/perception tests exit 0 at dde0f247. forced_failed_pick_test and forced_slip_test (simulation) NOT RUN yet.
Note: the three seeds ran before visible-feature positioning (3b) was merged in; the beaker estimate at the end is 26-32 mm off with a 9.7 mm sd and about 11 mm low in z, so it is a perception-accuracy gap, which step 3 addresses. Not fixed here.
Seed 2 place offset 74 mm is outcome SUCCESS; the success rule does not check the offset.

## Checkpoint 1 explanation (full file ~/scratch/20261220_cp1_explanation.md)
- Three switches: presend_step_limit (M940, from decision A), rest_no_cushion (M954, my fix, not from the task), guard_landing_push (M955, my fix, not from the task). All default False on the merged line.
- Seed 2 fails in both chains: the braking look-ahead latches at rest with the palm about 15-16 mm above the bench; the sent command is flat for 2-3 s while the source runs 0.1-0.4 rad ahead; no filter HOLD; pick gives up. M954 fixed only the exact-cushion case (room 1.33 mm), not room at or below 0.
- Seed 3 (cp1b) and seed 1 (cp1c): held beaker touches the hotplate on OVER, SHORTEN_ZERO holds 340 and 990 ticks, gap -0.83 and -1.41 mm. M955 cannot act there: the jump-through guard raises SHORTEN_ZERO before the sweep M955 changes runs.
- cp1c seed 3: braking latch on the held beaker against the bench, an unexplained gripper opening, drop, re-pick without weight.
- Seed 1 passed in cp1b only because a pick stall forced a second grasp; the clean place followed. The link is inferred, not measured.
- Step limit vs decision A: the filter checks the candidate (source command clipped to 3.33 mrad per tick), 84-88% of ticks at the clip; the executed step has median 0.3-0.95 mrad and is 0 on 790-1600 ticks per run while checked stays 3.33. Logging of both meets decision A; checking the executed step does not.

## Step 3 (added 2026-12-20, 23:50)
Merged line: overnight-2-step2 = overnight-2-step3 = fix2c merged (9f847376) + disagreement-record guard (c93d54a0) + image-check harness fixes (e27e1339 anti-aliasing off for the segmentation render, 7b0c3852 infeasible cells and partial occluder).
Image check (full, 4000 base images, data/runs/image_check_full/, log data/logs/image_check_full_20261220_233215.log; independent verifier recomputed from images.csv, numbers match): scored 3357 of 4509 rows (709 miss, 431 no_box).
| method | n | 2-D within 2.45 sd | 3-D within 2.80 sd | median error | median error/sd |
| visible-feature (on) | 3357 | 97.3% | 97.5% | 26.7 mm | 0.658 |
| no correction (off) | 3357 | 97.6% | 97.7% | 26.9 mm | 0.661 |
Worst strata (on, 2-D): 0.4-0.7 m / 15-30 deg occluded 91.2% (n 352), unoccluded 92.1% (n 379); 15-30 deg overall 94.7%. CHECKPOINT 3 (provisional: overall >= 95%, no stratum with n >= 20 below 90%): PASS.
Caveats: 12 of 24 strata are infeasible with the fixed camera (all of 0-15 deg; 15-30 deg beyond 1.0 m), not tested. The visible-feature correction does not improve coverage (on equals off within 0.3 points) and the median error is 27 mm everywhere, the same size as the 26-32 mm end-of-run beaker errors. Render-and-compare fit and earlier-view box convention not built. Pilot 1 failed on the empty deps (fixed by symlink), pilots 2 and 3 on a harness stub and an anti-aliased segmentation id.
