# Final message: seed 2 pick against the hotplate and seed 3 push solver (read-only; written 2026-12-28 16:50, saved before it was sent)

## Summary in plain words

Both parts are done, read-only: no source file, setting, model or test changed, nothing was pushed or merged, and `hotplate-camera` is untouched (I used throwaway scripts and temporary settings outside the repo). Each part has its own report on main. Following CLAUDE.md I had Haiku subagents write the throwaway analysis scripts from exact briefs; I ran the simulations, read the output myself and wrote the reports.

**Part 1, seed 2 (the pick stops at the hotplate).** The hotplate stands next to the beaker. The only part that comes close along the planned pick is the palm of the picking hand, and the closest it gets is 52.5 mm from the true hotplate (49.8 mm while lifting). The palm is allowed to come right up to its margin, so each phase can carry a margin of at most that much: 126.7 mm in the first phase, 135 mm in the second, then 52.5 mm while going in and 49.8 mm while lifting. Today's margin is 10 mm plus 3 times the estimate's uncertainty (17.8 mm), which is 63.4 mm, so it does not fit. Because the estimate is also 43 mm wrong, and wrong toward the hand, the filter actually sees the hotplate 14 mm closer and the room is only 38.5 mm while going in and 35.2 mm while lifting. Looking again with the neck from other angles (no driving) shrinks the uncertainty: 12 mm after 3 viewpoints, 8 mm after 8 (about 13 seconds of standing still, calculated), 6 mm after 15 (about 25 seconds). With 8 or more viewpoints the margin fits in every case I computed. But the true error of the estimate does not shrink: it stays about 20 mm (a steady bias along the line of sight), so after many looks the filter's number under-reports the error. The options and what each gives up are in the report. I chose none.

**Part 2, seed 3 (fails with the exemption on, passes with it off).** The arm is stopped by the filter itself, not by touching anything. At 81.25 s the forearm sits in the corner between the bench top and the beaker. The filter pushes the forearm away from the bench, which moves it toward the beaker, and back; it has 10 rounds for this and ends 1.4 to 2.4 mm short of its 0.5 mm accuracy line. It then holds the arm still for 2.4 seconds until the pick routine gives up. It is **not the speed limit**: no exempt part ever came near the bench, and a run with the speed limit removed is identical to the failing run. It is **not the hand going lower**: the two runs have the same joint angles to six decimals until 81.0 s. The difference is the set of checks the push solver has: with the exemption on, the hand-and-wrist checks against the bench are removed from the solver, and the same situation then needs 14 rounds instead of 6 to 7. With the solver allowed 20 rounds (a temporary setting, not a fix), seed 3 passes with the exemption on (place 16.86 mm). There is one thing I could not explain (see the technical block). Options and costs are in the report. I chose none.

## Technical block

**Commits on main (all local, not pushed).** Part 1 report: 732483f7. Part 2 report: 77ca8071. Progress entries: e17a20e7, 3cb36cef (the queued task A to E saved). The branch `hotplate-camera` is untouched (704a4432). This message: `20261228_1650_final_message_seed2_seed3.md`.

**Reports.** `docs/reports/20261228_1520_seed2_pick_hotplate_margin.md` (part 1), `docs/reports/20261228_1630_seed3_push_solver.md` (part 2).

**Runs (one at a time, 6 GB cap; logs under `data/logs/dec28/`, outputs under `data/m5/m6_*` in the worktree; scripts in `~/scratch/m6/`).**

| run | what | result | time |
|---|---|---|---|
| shadow seed 2 | filter records, robot gets the raw command (the planned path), observer on | SUCCESS 44.79 mm | 15.7 min |
| looks C0 | neck looks at the seed 2 pick stance, 4 noise seeds, 24 looks at one aim and 63 over 21 aims | table below | 1.8 min |
| seed 3 nospeed | exemption on, zone speed limit forced off | FAILURE, identical to the failing run | 12.6 min |
| seed 3 rounds20 | exemption on, solver rounds 10 to 20 | SUCCESS 16.86 mm, 0 holds | 17.5 min |
| seed 3 pairlog on, off | pair names of every solver call | same results as the earlier runs | 12.5 and 16 min |

**Part 1 tables (mm).** Smallest distance to the true hotplate, filter shapes, planned path (the palm is `left_palm_2`; fingers are exempt from the world; the arm links are the arm-world pairs, stop at margin + 20 mm; the palm stops AT its margin):

| phase | palm | link7 | cap of the phase | sd cap (10 + 3 sd = cap) | cap with the real run's estimate | sd cap with it |
|---|---|---|---|---|---|---|
| OVER | 129.7 | 146.7 | 126.7 | 38.9 | 88.4 | 26.1 |
| DOWN | 135.4 | 175.4 | 135.4 | 41.8 | 97.5 | 29.2 |
| IN, CLOSE | 52.5 | 110.0 | 52.5 | 14.2 | 38.5 | 9.5 |
| UP | 49.8 | 106.4 | 49.8 | 13.3 | 35.2 | 8.4 |

Check against the failed run's own recording: at 76.0 s the recorded palm|hotplate gap was 45.4 mm, margin 63.4 mm, room -18.0 mm; my reconstruction 45.0 mm. The estimate: sd 17.8 mm, true error 43.4 mm (+13.9 mm in x toward the hand, +41.1 mm in y), frozen from 47.95 s to 113 s while the sightings rose from 28 to 353 (same viewpoint).

Extra looks, no driving, base pose = truth, stand-in seeds 2 to 5 (means):

| viewpoints (aims) | sd | margin 10 + 3 sd | true error xy mean (max) | calculated standing time |
|---|---|---|---|---|
| 1 | 18.9 | 66.7 | 20.5 (30.5) | 0 |
| 2 (4) | 15.9 | 57.7 | 25.3 (35.5) | about 4 s |
| 3 (6) | 12.1 | 46.3 | 28.6 (33.0) | about 6 s |
| 5 (8) | 10.6 | 41.8 | 26.6 (32.1) | about 8 s |
| 8 (13) | 7.9 | 33.7 | 19.4 (26.9) | about 13 s |
| 15 (21) | 5.9 | 27.7 | 21.0 (25.3) | about 25 s |

The margin fits cap 49.8 from 3 viewpoints, the 35.2 case from 8. The sd levels off near 6 mm; the true error stays about 20 mm (-19 mm along the line of sight). The times are calculated (neck 60 deg/s, minimum-jerk 1.875 x step / speed, 5 Hz frames, 0.15 s delay, no settle time exists in the config), not run.

**Part 2 numbers.** ON: HOLD (SHAPE_RECHECK) 81.253 to 83.687 s, 366 ticks, 10 rounds each, final shortfall 1.38 to 2.35 mm against the 0.5 mm line; STALL 41.2 mm from the DOWN waypoint. Joint difference ON against OFF: 0.000000 rad every 0.5 s from 70.5 to 81.0 s; first over 0.001 rad at 81.307 s. Forearm (link5_2) gap to the bench, ON against OFF (mm): 81-82 s 49.3 against 41.0; 82-83 s 49.5 against 19.6; 83-84 s 49.6 against 15.1; 85-86 s 49.7 against 14.5. Zone speed table of the ON run: empty (the exempt parts never entered the 10 mm zone). Active pairs in ON: bench_top with link4, link5_1, link5_2, link6 and beaker with link5_2 (no hand pair); OFF additionally bench_top with palm_1, palm_2, link7_1, link7_2. Rounds needed at the 81.25 s tick: OFF 6 to 7, ON 10 or more (14 with the 20-round override).

**Not measured.** Part 1: other seeds' picks and stances; a localizer error (base pose = truth in the looks); the looks through the real look routine and a real settle time; the filtered path (only the planned one, shadow); a real run's 43 mm error was not reproduced by the replay. Part 2: other seeds; other round values than 20; why ON and OFF have identical joint angles from 78 to 81 s although OFF pushes hand pairs in those seconds (not explained; the "hand pairs help" reading is the best fit but its mechanism is not shown); the effect of exempting beaker|link5_2.

**Not built / guards.** No source, config, model or test changed in either tree (git status clean apart from the old `deps/` noise). The throwaway scripts and temporary overrides are in `~/scratch/m6/`. Haiku wrote the analysis scripts (`looks_pick.py`, `p1_*.py`, `p2_*.py`); the runner wrappers (`run_variant.py`, `seed_obs_mode.py`) and the sed copies of the Haiku scripts are mine. Their outputs were read and cross-checked by me against the recordings (for example the 45.4 mm palm gap).

**Decisions for David.**
1. Seed 2: which option, if any, for a neighbour hotplate in the pick (more neck looks before the pick at 6 to 25 s; remove the box-centre bias first; smaller sd factor or no sd for the palm against a neighbour; treat the neighbour like the target for the palm; a pick plan with more room; leave it).
2. If looks are wanted: how many viewpoints and where in the sequence.
3. Seed 3: which option (more solver rounds, 20 passes; keep the hand pairs in the solver at zero margin; let the forearm share the exemption; loosen the 0.5 mm re-check; step-shorten instead of holding; plan the pick to avoid the corner; leave it).
4. Whether the unexplained identical joint paths should be examined before any change.
5. Standing: merge of `hotplate-camera` (still not recommended: main passes all three seeds).
