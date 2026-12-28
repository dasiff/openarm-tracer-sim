# Seed 3: why the pick fails with the surface exemption on and passes with it off (read-only, part 2 of 2)

Written for: David, to decide what to do about the push solver spot found in the exemption build (row M1068). Nothing was fixed or chosen. No source, config, model or test changed (checked at the end: `git status` clean in the main tree and in the `hotplate-camera` worktree apart from the old `deps/` noise). Branch `hotplate-camera` at 704a4432. The recording-comparison scripts were written by a Haiku subagent from an exact brief; the run wrappers (`~/scratch/m6/run_variant.py`, temporary overrides applied in the process only) I wrote myself because each is under 25 lines; all throwaway, outside the repo. Simulations one at a time under `run_capped.sh`, 6 GB.

## 0. Runs used

| name | what | outcome | recording / log |
|---|---|---|---|
| ON | seed 3, exemption on (as built) | pick FAILURE: DOWN stall 41.2 mm short, recovery fails | `plugin_runs/run_20261228_043509.npz`, `data/logs/dec28/build_seed3.log` |
| OFF | seed 3, `surface_exemption` False (branch baseline) | SUCCESS, place 30.17 mm | `run_20261228_051653.npz`, `base_seed3_off.log` |
| nospeed (new) | exemption on, the zone speed limit forced to None (temporary override) | FAILURE, identical to ON (see 3) | `run_20261228_151844.npz`, `m6_seed3_nospeed.log` |
| rounds20 (new) | exemption on, push solver rounds 10 raised to 20 (temporary override, diagnostic only) | **SUCCESS, place 16.86 mm**, no hold | `run_20261228_153137.npz`, `m6_seed3_rounds20.log` |
| pairlog_on, pairlog_off (new) | the same as ON and OFF with the names of the pairs the solver pushed, skipped or shortened in every tick written out | same results as ON and OFF (3904 and 7128 calls) | `~/scratch/m6/pairlog_on.json`, `pairlog_off.json` |

## 1. What stops the arm

ON, the pick's DOWN move (starts 76.09 s) goes on as in OFF until 81.2 s, then:

- At 81.253 s the filter HOLDs (status HOLD, reason SHAPE_RECHECK) and holds every tick until 83.687 s: 366 ticks = 2.44 s at 150 Hz. In the 366 ticks the solver always uses its full 10 rounds, and the last sweep's worst remaining shortfall is 1.38 to 2.35 mm (median 2.26 mm), against the 0.5 mm stop line (`RESOLVER["stop_m"]`) that the shape re-check uses. A HOLD returns the last command, so the arm stands still (measured: the forearm stays 49.3 mm from the bench, the palm 59.3 mm) while the raw command keeps asking for the same pose; the routine sees the hand 41.2 mm short of the waypoint for 2.0 s and gives up (STALL, 83.7 s). Nothing touches anything: the arm is stopped by the filter, not by contact.
- Which pairs are active (from `pairlog_on.json`, every solver call 78 to 84 s). Pushed, in order of count: bench_top with left_link5_2 (3787 pushes) and left_link6 (3787), the **beaker with left_link5_2** (1848), bench_top with link4 (809) and link5_1 (762); shortened (step shortening, no push): the head brackets and camera body box against the upper arm (left_link1_2, link2). **No hand-class pair (palm, link7, finger, held beaker) appears at all**: the rule removed palm_1, palm_2, link7_1, link7_2 against the bench from the solver. The tick at 81.253 s, its 10 sweeps in order: bench|link5_2, bench|link6, bench|link4, bench|link5_1, bench|link5_2, bench|link6, (link4 skipped), bench|link6, bench|link5_2, **beaker|link5_2**, then bench|link6, bench|link5_2, beaker|link5_2 repeated for the remaining sweeps.
- The recorded worst shortfall after each sweep at 81.28 s (sweep: pair: mm): `0: bench|link5_2 30.5; 1: bench|link5_2 11.8; 2: bench|link6 5.1; 3: beaker|link5_2 15.0; 4: beaker 9.5; 5: beaker 7.2; 6: beaker 5.5; 7: beaker 3.9; 8: beaker 2.7; 9: beaker 1.6; 10: bench|link6 1.4`. The forearm (link5_2, link6) is pushed away from the bench top, and each push of the bench pair moves the forearm toward the beaker, and the other way round: the forearm stands in the corner between the bench top and the beaker. The beaker pair shortfall shrinks only by a factor of about 0.65 per sweep.

## 2. Forearm and bench: the rule-on run against the rule-off run

Filter shapes (the filter's own capsules, recorded joint angles) against the bench top (top at z 0.96), smallest gap per bin, mm:

| bin (s) | link5_2 ON | link5_2 OFF | link6 ON | link6 OFF | palm_2 ON | palm_2 OFF | left finger (exempt in ON) ON | OFF |
|---|---|---|---|---|---|---|---|---|
| 79-80 | 104.6 | 104.6 | 104.5 | 104.5 | 112.7 | 112.7 | 96.4 | 96.4 |
| 80-81 | 73.0 | 73.0 | 73.0 | 73.0 | 82.8 | 82.8 | 64.7 | 64.7 |
| 81-82 | 49.3 | 41.0 | 49.5 | 41.1 | 59.3 | 53.7 | 40.9 | 40.1 |
| 82-83 | 49.5 | 19.6 | 49.8 | 20.3 | 59.9 | 27.0 | 42.3 | 10.2 |
| 83-84 | 49.6 | 15.1 | 49.9 | 15.4 | 60.0 | 25.3 | 42.7 | 10.9 |
| 85-86 | 49.7 | 14.5 | 50.0 | 14.4 | 60.0 | 24.2 | 42.9 | 10.3 |

Until 81.0 s the two runs are the same to 6 decimals: the largest difference in any of the seven left joints, measured and commanded, is 0.000000 rad every 0.5 s bin from 70.5 s to 81.0 s (first difference over 0.001 rad at 81.307 s, over 0.01 rad at 81.373 s). The lowest palm height is the same in both (1.1013 m at 79-80 s, 1.0714 m at 80-81 s). So the hand does not go lower in the ON run before the failure; afterwards OFF goes lower (palm 1.0127 m at the end against 1.0485 m, held, in ON). In OFF the forearm settles 14.1 to 15.1 mm from the bench (its 10 mm margin plus the 5 mm work-surface stop), the fingers 9.9 mm; in ON the forearm is frozen 49 mm up.

## 3. Cause: the exemption's removal of the hand pairs, not the hand going lower and not the speed limit

Evidence:

1. **Speed limit: not involved.** The ON run's exemption report (`run_20261228_043509.exempt.json`) has an empty `zone_speed` table: no exempt part ever entered the 10 mm danger zone of the bench, so the limit (0.04 m/s) never acted (palm gap 59.3 mm, left finger 40.9 mm at the hold). The nospeed run (limit forced off) is **identical** to ON: joint angles differ by 0.0 rad over the whole recording, the same HOLD from 81.253 to 83.687 s (366 ticks), the same sweep log, the same STALL 41.2 mm short.
2. **The hand does not go lower before the failure** (section 2: same joints to 6 decimals until 81.0 s, same palm height).
3. **What differs is the set of pairs in the solver** (`pairlog_off.json`): from 78 s on OFF also pushes `bench_top|left_palm_2`, `left_link7_1` and `left_link7_2` (854, 746 and 679 pushes in 78 to 84 s), and its recorded method categories read "forearm, hand" (ON: "forearm, upper_arm" only). The exemption removes these pairs (touch.py rule, M1068), so ON has no hand pair in any sweep.
4. **Same state, different convergence.** At 81.25 s both runs start from the same pose and command. OFF takes 6 rounds (KONG_PUSH, `pairlog_off` i=3084) or at most 7 (81.28 s recording), ending at 0.38 to 0.58 mm; ON uses 10 rounds and ends at 1.4 mm. At the instant, OFF's palm pairs are pushed in rounds 1 to 3 and then skipped, and the bench|link5_2, bench|link6, beaker|link5_2 pushes follow; ON runs the same three forearm pairs alone.
5. **The rounds are the immediate limit.** With the same exemption and the push solver allowed 20 rounds (rounds20 run, a temporary override outside the repo): the same tick needs **14 rounds** (after sweep 14 every pair is under the 0.5 mm line, the worst left is a head bracket pair at 0.495 mm; the forearm pairs are at 0.66 mm after sweep 13), no HOLD occurs in the whole run (0 holds), 58 ticks use 10 or more rounds, and seed 3 **succeeds, place 16.86 mm** (OFF: 30.17 mm).

OFF is on the same edge, only less far over it: it also holds in 10 ticks (3 at 81.0-81.5 s, 7 at 81.5-82 s, final shortfall 0.38 to 0.76 mm) and recovers because the next tick's command differs; ON never recovers because the HOLD freezes the arm and the raw command stays the same.

What I did NOT explain: the joint angles of ON and OFF are identical to 6 decimals from 78 to 81 s although OFF pushes hand pairs in those seconds (method "hand") and ON does not. If the hand pushes had moved the wrist they should differ. I did not find out why (candidates: the forearm push of the same sweep re-solves the arm to the same hand target; the hand pushes had a shortfall too small to move anything). So "the hand pairs help the forearm squeeze" is the best reading of points 3 to 5, but I have not shown the mechanism of the help.

So the cause is **something else than the speed limit or the hand going lower**: removing the hand pairs from the solver leaves a forearm squeezed between the bench top and the beaker, which the push solver resolves in 14 rounds (with the hand pairs: 6 to 7), above its limit of 10. It is the combination of (a) the exemption's removal of the hand pairs, (b) the forearm corner pair beaker|link5_2 with bench|link5_2, link6, and (c) the 10-round limit with a 0.5 mm re-check; with any one different it passes.

## 4. Options (no choice made; each gives up something)

1. **More rounds for the push solver** (`RESOLVER["rounds"]`, M293, now 10). Seed 3 passes with 20 (16.86 mm). Gives up: more computing on the worst ticks (14 sweeps against 10); it changes a decided number (M293), and ticks that reach 10 rounds today (all HOLDs) would behave differently, so other runs' recordings change; only the diagnostic seed 3 was run with 20.
2. **Keep the hand pairs in the solver, but with the exempt surface's margin treated as zero** (the pairs push only when the hand would actually penetrate), instead of removing them. Gives up: simplicity (the rule is currently "no margin, no push"), and it needs a new algorithm choice (not built).
3. **Let the forearm links share the exemption for the same surface** (link5, link6 against the bench in a pick). Gives up: the margin of the forearm over the bench, which is the one pair that decides the squeeze (it sits 14 mm above the bench in OFF anyway); it goes beyond your list of exempt parts (wrist, hand, fingers, held object).
4. **Loosen the shape re-check** (0.5 mm `stop_m`) to about 2.5 mm so the ON tick (final 1.4 to 2.4 mm) passes. Gives up: the accuracy of the gap rule in every tick (a decided number, SF-31).
5. **Do not freeze on SHAPE_RECHECK**: step-shorten the arm instead of holding (the filter already has step shortening). Gives up: the conservative property that an unresolved push stops the arm; a change to the hold logic.
6. **Avoid the corner by planning**: a pick whose forearm does not end between the bench and the beaker (a different elbow posture or stance). Gives up: planner or stance-search work (not built); not measured whether other seeds need it.
7. **Leave it.** Seed 3 then fails with the rule on and passes with it off; main passes all three seeds.

## 5. Not measured

- Only seed 3 (and only the left arm); the same squeeze may or may not occur in other seeds.
- Why the paths are identical until 81 s despite the extra OFF pushes (section 3).
- The 20-round run was one run; I did not try other values (14 is the largest round count it used at the 81.25 s tick, in 58 ticks 10 or more).
- Only the speed limit as built (one value, 0.04 m/s) was switched off; the exempt parts never entered the zone here, so nothing was learned about the limit's own effect in seed 3.
- The pair `beaker|left_link5_2` is the forearm against the target beaker (the target exemption covers the wrist and hand only); I did not test the effect of exempting it.

## 6. Decisions for David

1. Which option for seed 3 (section 4), if any; the one with a number already tried is more rounds (20 passes).
2. Whether the forearm may be part of the exemption in a pick (changes your list of exempt parts).
3. Whether the unexplained identical joint paths (section 3) should be examined before any change to the solver or the rule.
