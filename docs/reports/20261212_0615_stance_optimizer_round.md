# Job 5: stance optimizer round, rerun against Dec 10

Date: 2026-12-12 06:15. Run manager, Shabbat run. Code: main fd35f74 (frozen worktree ~/runs/stance_round_shabbat/code, detached), with its own copy of
data/stance_optimizer; the Dec 10 outputs are kept in ~/runs/stance_round_shabbat/dec10. Dec 10 report: docs/reports/20261210_0912_stance_twins_search.md.
Queue job 50_job5, 01:03 to 05:51, every stage exit 0.

## Result

Every stance result is the same as on Dec 10. Only the run times differ (about 6 to 17 percent faster).

| | Dec 10 | Shabbat |
|---|---|---|
| layouts | 55 | 55 |
| optimizer finds a stance | 29 | 29 |
| exhaustive grid finds one | 26 | 26 |
| both / optimizer only / grid only / neither | 25 / 4 / 1 / 25 | 25 / 4 / 1 / 25 |
| optimizer at least as good (of the 25 both found) | 15 | 15 |
| median optimizer evaluations per layout | 1077 | 1077 |
| median optimizer time per layout | 215 s | 201 s |
| exact checks on the picks (stance_optimizer_exact) | identical per scene, 968 s | identical per scene, 855 s |
| missed-stance check (26 layouts without a stance) | identical per layout, 665 s | identical per layout, 552 s |
| warm start (stance_optimizer_warm) | identical rows and summary | identical rows and summary |

"Identical" means the JSON outputs (compare.json summary; exact.json scenes; missed.json layouts; warm.json settings, summary and rows) match
exactly once the timing fields are removed.

## Stages, time and peak memory

| stage | wall time | peak RSS |
|---|---|---|
| search | 2 h 57 min | 2.7 GB |
| grid | 1 h 21 min | 2.9 GB |
| compare | 1 s | 0.2 GB |
| exact | 14 min | 3.6 GB |
| missed | 9 min | 3.5 GB |
| warm | 6 min | 2.6 GB |

All ran under CAP_GB=4. By the memory rule (peak x 1.25 + 0.5 GB) the exact and missed stages need about 5 GB; they fitted under 4 GB here, but
the cap is tight for them.

## Reading

- The optimizer round is deterministic on this code: two runs a day and a half apart give the same stances, the same exact-check results and the
  same misses. The Dec 10 findings stand unchanged (layout_012 still lost by the optimizer and found by the grid).
- Nothing in the code between the Dec 10 run and fd35f74 changed the stance search's results.

## Needs a decision

Nothing new. The Dec 10 open items stand (the M535 tightening, the missed layout_012).
