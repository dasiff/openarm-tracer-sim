# Check order what-if: early exit at the first failure (task F9, Dec 13)

Status: COMPLETE as an offline what-if. No simulation was run and no file in src/ or config was changed. The records already had every per-part time and pass/fail result, so nothing was re-run.
Script: experiments/check_order_whatif.py (new; numpy only, no MuJoCo, so no run_capped). Output: data/check_order/whatif_summary.txt and data/check_order/whatif.json (git-ignored).
Inputs: the exact-check profile data (data/exact_check/sample100.jsonl, passers.jsonl, from the exact-check-profile worktree, report docs/reports/20261213_0540_exact_check_profile.md), and the population records ~/runs/layouts30_shabbat/code/data/logs/stance_failures/checks.jsonl (911 computed checks, 17 passers, 894 failures).

## Model

- Parts: clearance, body, view, occlusion, ik, place (the six GROUPS of src/full_check.py). Today's order is GROUPS.
- A failing candidate stops at the first part of the order that fails when run alone. Its cost is the sum of the part times up to and including that part. A passing candidate runs all six.
- Dependencies (from the code, src/full_check.py):
  - ik before place. Place draws its random starts after the IK path check (part 5 comment, and `_solve_stance` line 575 draws from the same generator). Moving place ahead of ik would change its random starts, so its result would be unmeasured. This order is kept fixed: 360 valid orders of the 720.
  - clearance, body, view and occlusion draw no random numbers and read no output of another part, so they are free relative to each other and to ik. ik draws from the seed's start state either way.
  - dry_run (the trial run) runs only on candidates that pass all six, and needs their approach angles from ik and place. It is always last and is the same in every order, so it is reported apart.
- Group times are upper bounds: the real check also stops inside a group at its first failing item.

## Results (per candidate, seconds)

Failure figures: the 98 failures in the sample. Pass figures: the 17 full-check passers (recorded pass; see caveat 2).

| order | fail mean | fail median | pass mean | pass median | weighted mean (911) | total hours, 911 |
|---|---|---|---|---|---|---|
| today: clearance > body > view > occlusion > ik > place | 2.27 | 0.46 | 40.97 | 39.57 | 2.99 | 0.76 |
| cheapest first by median: view > clearance > body > occlusion > ik > place | 1.97 | 0.01 | 40.97 | 39.57 | 2.69 | 0.68 |
| fastest on average (same as cheapest first) | 1.97 | 0.01 | 40.97 | 39.57 | 2.69 | 0.68 |

Per-part times (sample, 98 failures plus 17 passers): clearance median 0.11 s, body 0.34 s, view 0.01 s, occlusion 0.45 s (mean 0.61), ik 1.38 s (mean 4.28), place 26.09 s (mean 26.21).

Passer time with the trial run: the trial run is about 23 s (median 22.9 s over the 15 passers that reached it; 4 of 15 fail it, all at the stall check). It is the same in every order, so it does not change the ranking. Adding it, a passer costs about 64 s on average.

Cheapest-first by median gives the same order as the fastest on average.

Worst orders (for scale): ik > place first, weighted 10.47 s. Today's order ranks 17th of 360.

## Search over all 360 valid orders

- Fastest on average: view > clearance > body > occlusion > ik > place, weighted 2.69 s, against 2.99 s today. The saving is 0.30 s per candidate, about 4.6 minutes over the 911.
- Runners-up differ by 0.01 to 0.04 s: view > clearance > occlusion > body > ik > place (2.70); view > body > clearance > occlusion > ik > place (2.70). Every order in the top 6 puts view first.
- Bootstrap over the 98 sampled failures (2000 resamples): the fastest order is view > clearance > body > occlusion > ik > place in 41 % of resamples; view > clearance > body > ik > place > occlusion in 24 %; today's order in 0 %.
- Sensitivity: with the two ik-alone passers taken at face value (caveat 2), the fastest order is unchanged.

Read the result as: put view first (view fails in 72 of the 100 sampled candidates, and takes 0.01 s to say so). The order of clearance, body, occlusion and ik after it is almost flat (within 0.04 s).

## Scaling to the 911 candidates

- Population (from the records): 911 computed checks, 17 passers, 894 failures.
- Expected total for the 911 = 894 x fail mean + 17 x pass mean. Today: about 2 730 s, 0.76 h. Cheapest-first: about 2 450 s, 0.68 h.
- Population check of the sample: the first failing part under today's order (from the whole-check records, which stop at the first failure) is view 63.8 % (sample 63.3 %), clearance 21.4 % (14.3 %), ik 7.2 % (12.2 %), place 4.8 % (4.1 %), body 2.2 % (4.1 %), occlusion 0.7 % (2.0 %). Stratified by these population shares, today's fail mean is 2.31 s, against 2.27 s from the simple sample mean. The sample is representative enough for this ranking.
- The records cover 29 layouts with computed checks (the brief says 30 layouts). Candidate counts per layout are very uneven: 17 layouts with 50 each, the others 1 to 43. The sample is a simple random draw from the 911, not stratified by layout.

## Caveats

1. Sample, not the full set. The failure times come from 98 of the 894 failures. The population weights are from the records; the per-part times are the sample's.
2. The two passers that fail ik alone (303488-20261211224415-1, 304704-20261211232803-15; open issue 2 of the profile report, not traced). The records say both passed the whole check, so they are counted as passing. At face value they would exit at ik; the fastest order does not change.
3. Place start state. Place's standalone result differs from the whole check's place state in 8 sample records and in all 15 passers (open issue 1; the place answers still agree with the record on the passers). Place's results are used only in the ik-before-place order, as measured. No order that puts place earlier was measured, and such an order would draw different random starts, so its result is unknown.
4. Group times are upper bounds (see Model), so the real early exit inside a group would be a little cheaper than the figures above.
5. A part's result in a new order is assumed to equal its standalone result. The code path supports this for clearance, body, view, occlusion and ik (no shared random draws, no output read by another part), but it is not tested in a real run of a reordered check.
6. Not measured: the search's own gates (path-in check, body gate in src/stance_select.py) and the trial run on failing candidates (cannot run: no approach angles).

## Needs a decision (David)

- Whether to move the view part to the front of the check. Options: (a) keep today's GROUPS order (the M398 row, decided Dec 3); (b) move view first, the rest in today's order (this is the fastest order found: about 0.30 s less per candidate, about 4.6 min over the 911, no change to any result); (c) also reorder clearance, body, occlusion and ik: the gain is at most 0.04 s more and within noise, so not recommended on this evidence. Nothing was changed. Any change to src/full_check.py GROUPS is David's decision (it changes the check's order, though not its answers).
- Whether to trace open issues 1 and 2 before this ranking is used. These are the same open items as in the profile report. The ranking depends on them only through the two passers and the 8 place records, and the result stands either way.

## Not run

- The full 894 failures (not profiled; only the sample of 98 has per-part results).
- Any reordered check run for real (the what-if assumes independence, caveat 5).
