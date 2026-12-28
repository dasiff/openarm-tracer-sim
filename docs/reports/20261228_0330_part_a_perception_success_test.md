# Part A: a suite test for one whole pick-and-place with the camera on

Date 2026-12-28 (runs 2026-12-27 20:53 to 21:27). Code: `experiments/pipeline_perception_success_test.py` (new), `experiments/run_tests.sh` (one list entry and one run line).

## What the test does
It runs `experiments/pipeline_pick_place_run.py --seed 1 --perception` (the whole run: drive in, pick, carry, place) as a subprocess and reads the run's `summary.json`.
Three checks: the run wrote its summary; the summary says `object_source` is `perception` (the camera chain, not the true object positions); `outcome` is `SUCCESS` and the exit code is 0.
That is the run's own success check; **the test adds no threshold of its own.** It is in the suite's 6 GB list (`BIG6`) and runs after `runner_limits_selftest`.

## Results (one run each, seed 1, cap 6 GB)

| Tree | Result | Place offset | Run time | Peak memory |
|---|---|---|---|---|
| main (at 4eb231be, before this commit) | 3 of 3 checks pass, exit 0 | 9.44 mm | 18 min 18 s | 4.30 GB |
| `hotplate-camera` (the test file copied in, not committed there) | 2 of 3 pass, exit 1, as expected | 100.71 mm | 15 min 58 s | 4.56 GB |

Failure text on the branch (its own words): "the plan finished but the task check failed (the beaker is not on the hotplate and at rest); failed steps passed over: place DOWN: the floor (15 mm below the target) reached without landing". This is the stall of row M1067 (margin growth).

The memory peak (4.3 to 4.6 GB) is above the 4 GB default cap, so the 6 GB list is right. The copy of the test in `~/projects/ot-hotplate-camera/experiments/` is untracked there and was left in place.

## Not done / for David
- The suite's time limit for this test is set by the runner from past runs (none yet on record, so the first run sets it).
- One seed only (as asked). Seeds 2 and 3 take another 18 minutes each.
