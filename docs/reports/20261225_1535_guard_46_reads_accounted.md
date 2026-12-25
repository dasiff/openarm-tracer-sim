# Task F (read-only): the 46 "unlisted" reads of the lost-sweep branch review, accounted for

Written for: David. Read-only. No code or test was changed. Method: the guard test's own scanner (`experiments/no_peeking_guard_test.py` `scan_module`) run on the current main and on the pre-merge main (commit 2dd4b39f, files copied to a scratch folder), compared with the branch review's log (`~/scratch/p11/logs/guard_branch_20261224_032146.log`) and the review report (`docs/reports/20261224_0320_lost_sweep_review.md`, section c).

## Plain-language summary
All 46 are accounted for. Only 14 were new reads; the other 32 are reads that main already had and had already approved. The branch's guard test showed them as "unlisted" only because its approval list was pinned to line numbers, and the branch moved those lines (it added text to the two files). The merge approved the 14 new reads, and main's approvals, which are keyed by function and code text instead of line numbers, already covered the other 32. The "two-read difference" in the review (25 reads scanned in depth_check.py, 23 counted) is also explained: 2 of the old approvals still matched by luck of line number on the branch.

## The numbers
| file | reads the scanner finds now | reads on pre-merge main (2dd4b39f) | new since | unlisted on the branch | explained as |
|---|---|---|---|---|---|
| `src/depth_check.py` | 25 | 11 (all in `camera_pose`) | 14 (all in `upper_body_points`) | 23 | 14 new + 9 old reads whose line-pinned labels went stale (the file grew; 9 of the 11 old labels reported "no such read"; the other 2 still matched, so 25 - 2 = 23) |
| `src/self_orientation.py` | 23 | 23 (in `home_sweep_radius_m` 20 and `base_half_length_m` 3, as listed by the scanner) | 0 (the sets are identical: same function, same code text, same kind of read) | 23 | 0 new + 23 old reads; all 21 old labels (21 entries cover 23 reads, some entries cover 2 or 3 identical reads) went stale because the branch's added text shifted the lines by 9 (labels at 305 to 358, reads now at 314 to 367) |
| total | 48 scanned (25 + 23) | | 14 | 46 (23 + 23) | 14 new + 32 old (9 + 23) |

(The guard counts 23 + 23 = 46 unlisted; the scanner finds 25 + 23 = 48 reads; the difference is the 2 depth_check reads whose old labels still matched.)

## Where each group is approved now
- The 14 new reads: the 14 rows added to `APPROVED_READS['src/depth_check.py']` for `upper_body_points` by commit 8d49bae3 (category ROBOT MODEL, "own model geometry / private scratch copy at the home pose").
- The 9 old `camera_pose` reads, and the 2 that matched: 11 rows for `camera_pose` in the same list (keyed by function and code text, so they did not need to change).
- The 23 `self_orientation.py` reads: 21 rows (`home_sweep_radius_m` 18, `base_half_length_m` 3) with counts that sum to 23; keyed by function and code text, unchanged by the merge.
The merge report's sentence "self_orientation.py adds none" is correct in this sense: the branch added no read there; the 23 are the same ones main had approved.

## Checked, with this check
`scan_module` on `src/depth_check.py`: 25 reads, 25 approval rows (11 + 14), all matched. On `src/self_orientation.py`: 23 reads, 21 rows. On the pre-merge copies: depth_check 11, self_orientation 23, and the self_orientation read set (function, code, kind) equals today's. The guard test as a whole stays red only on `localizer_log.py:67` and `odometry_log.py:41` (merge report), which this task did not touch.
Note: I did not re-run the branch's own guard test; the branch numbers (23 and 23, the 9 stale labels in depth_check, the 21 in self_orientation) are read from its saved log.
