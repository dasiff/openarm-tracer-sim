# Saved results marked STALE (hotplate became a free-jointed object, David, Dec 24 2026)

Since the hotplate build (commits 0ff70690 to 2372f3a2 on main) the hotplate is a free body (joint `task_hotplate_free`, mass 2.0 kg PROVISIONAL, held by friction only). The scene has one more
free joint, so `nq` went from 105 to 112 and `nv` from 93 to 99, and the beaker's qpos address went from 98 to 105. David's decision: these results are MARKED STALE here. Nothing was
regenerated, moved or deleted. A stale result stays on disk exactly as it was; do not compare a new run with it as if it were the same scene until it is regenerated (David decides which are regenerated, and who runs them).

The list is section C of `docs/reports/20261224_1632_hotplate_freejoint_impact.md`, with the paths found on disk. Decisions-log row: M1038.

| Saved result | Where | Why it is stale |
|---|---|---|
| Manual bench reference, Dec 10 (88c1281) | `experiments/baselines/manual_reference_20261210_88c1281.csv` (+ README, environment files) | One more body and extra bench contacts: the last decimals would likely change (not tested). |
| Manual bench reference, Dec 24 (828ed3b) | `experiments/baselines/manual_reference_20261224_828ed3b.csv` | Same. |
| Manual headless-cameras baseline | `data/cc_baseline/manual_headless_cams.csv` | Same. |
| Recordings and their replays | `data/recordings/*` (replay through `src/replay.py`) | `nq` (105 to 112) and the model hash changed: an old recording no longer fits the model. |
| Stance, reach, localization and home-clearance maps | under `data/` (`data/reach_map`, `data/localization_map`, `data/bench_region_cache` and the stance reports `data/stance_select*_report*.json`, `data/bench_stance_last.json`) | Built with the hotplate as static furniture at the configured place. |
| Layout runs | outputs of `experiments/layouts30_*.py`, `experiments/beaker_hotplate_layout_search.py`, `experiments/place_tracking_main.py` (for example `~/runs/layouts30*`) | They moved the hotplate by `body_pos`; now they write `qpos` (changed in Step 2), so old outputs came from the fixed hotplate. |
| Dec 15 pick-end run and the other baselines in `docs/progress.md` | `data/pick_end_20261215/*`, the baselines named in `docs/progress.md` | Made with the fixed hotplate. |

The file `claude/dec20-decisions.md`, where David asked for the same marks, does not exist in this repository or on this machine; the marks are here and in the decisions log (M1038).
